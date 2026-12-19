/**
 * @file cvi_camera_daemon.c
 * @brief LicheeRV Nano (SG2002) 板载相机采集、共享内存发布与硬件 JPEG 预览。
 * @note 可以把它类比成 STM32 的「TIM 触发 ADC → 硬件滤波 → 多路 DMA 分流」：
 *       GC4653 感光芯片 ── MIPI CSI 高速排线 ──> VI（接收 2560×1440 原始像素）
 *           └─> ISP（图像信号处理器：硬件逐像素去噪、校正颜色，自动曝光 AE 和
 *                    自动白平衡 AWB 根据统计量更新曝光与颜色增益，无需在主循环逐像素计算）
 *                 └─> VPSS（硬件缩放和格式转换，同一路图像最多分成三路）
 *                        ├─ Chn 0：默认 640×480 RGB888 → 共享内存 → TPU 装甲板检测
 *                        ├─ Chn 1：默认 640×480 NV21 → 取第一平面 Y → 共享内存 → AprilTag
 *                        └─ Chn 2：默认 320×240 NV21 → VENC 硬件 JPEG → 上位机 TCP 预览
 * @note VB（Video Buffer）像一组预先切好的 DMA 缓冲，每块是连续的物理内存。
 *       CPU 读取时查 16 槽「物理地址 → 虚拟地址」表，复用映射；每帧失效 CPU
 *       数据缓存，类似 STM32H7 在 DMA 收完后调用 SCB_InvalidateDCache，避免读到旧图。
 * @note 预览发的是 JPEG 码流而不是整张未压缩像素，字节数随画面和质量因子变化。
 *       上位机通常在 TCP 5600 看预览；没有客户端且未传入 JPEG 输出 fd 时，不提交 JPEG 编码，
 *       但仍取走并归还已启用的预览通道帧。发不出去就跳过预览；发出部分字节后仍不能完成，
 *       就断开该客户端，避免为慢连接一直等待。
 */
#ifndef _POSIX_C_SOURCE // 已由构建环境指定 POSIX 接口版本时沿用。
#define _POSIX_C_SOURCE 200809L // 公开单调时钟、共享内存等 POSIX.1-2008 接口。
#endif // _POSIX_C_SOURCE

#include <arpa/inet.h> // IPv4 地址、端口与网络字节序转换。
#include <errno.h> // 区分暂时不可读写、信号中断和真正的 I/O 故障。
#include <fcntl.h> // 文件打开标志和描述符的非阻塞配置。
#include <inttypes.h> // 用 PRIu64 可移植地打印帧序号和时间戳。
#include <netinet/in.h> // IPv4 监听地址和 TCP 协议常量。
#include <netinet/tcp.h> // TCP_NODELAY 选项。
#include <poll.h> // 查看描述符是否就绪，并限制等待时间。
#include <signal.h> // 捕获退出信号和忽略 SIGPIPE。
#include <stdbool.h> // 用布尔值表示通道和输出状态。
#include <stdint.h> // 用固定宽度整数描述像素、时间戳和协议字段。
#include <stdio.h> // 写图像文件、命令帮助和运行日志。
#include <stdlib.h> // 转换命令行数字和分配 JPEG 包描述表。
#include <string.h> // 初始化 SDK 结构、拷贝像素及格式化错误原因。
#include <sys/file.h> // 用 flock 保证只有一个进程占用相机。
#include <sys/mman.h> // 建立共享内存映射并识别映射失败。
#include <sys/socket.h> // 建立和管理 TCP 监听与客户端套接字。
#include <sys/stat.h> // 创建共享内存所在目录。
#include <sys/uio.h> // 用 iovec 和 writev 一次发送多段不相邻的内存。
#include <time.h> // 读取不受系统对时影响的单调时钟。
#include <unistd.h> // 读写和关闭描述符、切换目录及调整共享内存大小。

#include "bsp/camera_shm.h" // 采集进程与视觉进程约定的共享内存帧布局。
#include "cvi_buffer.h" // 按像素格式和硬件对齐要求计算缓冲块大小。
#include "cvi_ae_comm.h" // SDK 的自动曝光（AE）公共类型。
#include "cvi_awb_comm.h" // SDK 的自动白平衡（AWB）公共类型。
#include "cvi_comm_isp.h" // 图像信号处理器的公共配置结构。
#include "cvi_ae.h" // SDK 的自动曝光控制接口。
#include "cvi_awb.h" // SDK 的自动白平衡控制接口。
#include "cvi_comm_sns.h" // 感光芯片接入 ISP 所需的公共类型。
#include "cvi_comm_vb.h" // 物理视频缓冲池的属性和编号类型。
#include "cvi_isp.h" // 读取和设置图像信号处理器的配置。
#include "cvi_sns_ctrl.h" // SDK 的感光芯片驱动控制接口。
#include "cvi_sys.h" // 映射视频物理内存并失效 CPU 数据缓存。
#include "cvi_vb.h" // SDK 的视频缓冲池管理接口。
#include "cvi_venc.h" // 向硬件 JPEG 编码器送帧并取回码流。
#include "cvi_vi.h" // 配置视频输入设备。
#include "cvi_vpss.h" // 配置硬件缩放分流并从输出通道取帧。
#include "sample_comm.h" // SDK 封装好的传感器配置、流水线启停和模块绑定。

/* ===================== 运行参数与退出信号 ===================== */

static volatile sig_atomic_t g_running = 1; // 信号处理函数只改此标志，主循环负责退出和清理。

/** @brief 收到退出信号时通知主循环停止，不在信号处理函数中释放资源。 */
static void handle_signal(int sig) {
    (void)sig; // SIGINT 和 SIGTERM 都走同一条退出路径，不区分信号编号。
    g_running = 0; // 通知预热、采集和预览发送循环停止。
}

/** @brief 相机图像规格、输出方式和安装方向的启动配置。 */
typedef struct {
    const char *output_path; // 最新一帧 P6 PPM 彩图的路径。
    const char *ini_dir; // 存放 sensor_cfg.ini 的目录，供 SDK 查找感光芯片配置。
    char shm_name[257]; // 规范化的 POSIX 共享内存名；空串表示不发布。
    uint32_t width; // 共享内存和 PPM 使用的采集宽度，单位 px。
    uint32_t height; // 共享内存和 PPM 使用的采集高度，单位 px。
    int target_fps; // 目标采集帧率，单位帧/s。
    int warmup_frames; // 启动后丢弃的帧数，给自动曝光和白平衡留出收敛时间。
    int jpeg_fd; // 调用方传入的预览输出描述符，负数表示未提供。
    uint32_t jpeg_quality; // 硬件 JPEG 质量因子，范围 10..99。
    uint32_t preview_width; // JPEG 预览宽度，单位 px。
    uint32_t preview_height; // JPEG 预览高度，单位 px。
    uint32_t preview_fps; // JPEG 预览帧率上限，单位帧/s。
    uint32_t preview_listen; // TCP 预览端口；0 表示不监听。
    bool write_ppm; // 是否把最新彩图写到本地文件。
    bool once; // 是否在第一帧处理结束后退出。
    bool letterbox; // 是否保持画面比例并在空白处补边。
    bool mirror; // 是否左右镜像，补偿相机安装方向。
    bool flip; // 是否上下翻转，补偿相机安装方向。
    bool packed_rgb; // 为 true 时强制 Chn 0 输出交错 RGB888，默认 SHM 优先三平面 RGB888。
} CameraCliOptions;

/** @brief 读取本机单调时钟，返回微秒；读取失败时返回 0。 */
static uint64_t now_monotonic_us(void) {
    struct timespec ts; // POSIX 时钟把时间拆成整秒和余下的纳秒。
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) { // 用单调时钟，避免校准系统时间导致采集间隔跳变。
        return 0; // 失败时不能使用 ts，返回固定值。
    }
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)(ts.tv_nsec / 1000L); // 统一成整数微秒。
}

/** @brief 解析无符号十进制参数；语法错误或溢出时返回 UINT32_MAX。 */
static uint32_t parse_u32(const char *value) {
    char *end; // strtoul 在这里返回第一个没有被解析的字符。
    errno = 0; // 清除旧错误，避免把前一次系统调用的错误记到这次转换上。
    const unsigned long parsed = strtoul(value, &end, 10); // 先用库函数按十进制取值，再收窄到 32 位。
    // 拒绝空串、前导空白、正负号、尾随字符，以及库函数报告的转换错误。
    if (value[0] < '0' || value[0] > '9' || *end != '\0' || errno != 0 ||
        parsed > UINT32_MAX) { // 转换结果必须能放入 uint32_t。
        return UINT32_MAX; // 这个值超出所有调用方接受的参数范围。
    }
    return (uint32_t)parsed; // 已确认收窄不会截掉有效位。
}

/** @brief 填充默认值、解析启动参数并检查相机、共享内存和预览的尺寸限制。 */
static bool parse_cli(int argc, char **argv, CameraCliOptions *opt) {
    bool output_explicit = false; // 区分默认 PPM 路径和使用者明确要求保留的文件输出。
    opt->output_path = "/tmp/drone-lab/latest_camera.ppm"; // 默认在临时目录更新最新一帧。
    opt->ini_dir = "/mnt/data"; // 默认从板端数据目录加载相机配置。
    opt->shm_name[0] = '\0'; // 默认不创建共享内存，命令行指定后才启用。
    opt->width = 640; // 主采集通道默认宽度，单位 px。
    opt->height = 480; // 主采集通道默认高度，单位 px。
    opt->target_fps = 30; // 采集默认每秒处理 30 帧。
    opt->warmup_frames = 15; // 起始 15 帧只取出归还，不发布。
    opt->jpeg_fd = -1; // 默认没有调用方传入的 JPEG 出口。
    opt->jpeg_quality = 50; // 预览使用质量因子 50，平衡画质和传输量。
    opt->preview_width = 320; // 默认只压缩 320 px 宽的小图，不改变主采集宽度。
    opt->preview_height = 240; // 预览高度默认 240 px，配合宽度提供 4:3 画面。
    opt->preview_fps = 10; // 预览最多每秒发 10 帧，低于采集帧率。
    opt->preview_listen = 0; // 不指定端口就不在板上开启 TCP 监听。
    opt->write_ppm = true; // 默认保留一份可直接检查的 PPM 彩图。
    opt->once = false; // 未要求单次采集时持续刷新。
    opt->letterbox = true; // 默认等比缩放，避免物体被拉宽或压扁。
    opt->mirror = false; // 默认保留传感器原有的左右方向。
    opt->flip = false; // 默认保留传感器原有的上下方向。

    for (int i = 1; i < argc; ++i) { // 跳过程序名；带值的选项在分支内多消耗一项。
        const char *arg = argv[i]; // 留住当前选项名，便于匹配和报错。
        if (strcmp(arg, "--output") == 0 && i + 1 < argc) { // 后面必须有文件路径。
            opt->output_path = argv[++i]; // 借用命令行字符串，进程存续期间有效。
            output_explicit = true; // 即使开启共享内存，也不因此自动关掉文件输出。
        } else if (strcmp(arg, "--no-ppm") == 0) { // 可以仅运行共享内存或预览输出，不写文件。
            opt->write_ppm = false; // 避免每帧产生额外的文件写入。
        } else if (strcmp(arg, "--ini-dir") == 0 && i + 1 < argc) { // 指定板端传感器配置目录。
            opt->ini_dir = argv[++i]; // SDK 后续从该目录读取 INI。
        } else if (strcmp(arg, "--shm-name") == 0 && i + 1 < argc) { // 指定视觉进程也能打开的共享对象名。
            // 按生产者和消费者共同的规则补齐名称格式，并防止超出缓冲区。
            if (!drone_cam_shm_normalize_name(argv[++i], opt->shm_name, sizeof(opt->shm_name))) {
                fprintf(stderr, "drone-camera: invalid shared memory name '%s'\n", argv[i]); // 报出未通过校验的原名。
                return false; // 避免带着无法打开的名称继续初始化硬件。
            }
        } else if (strcmp(arg, "--width") == 0 && i + 1 < argc) { // 主图宽度与预览宽度独立配置。
            opt->width = parse_u32(argv[++i]); // 先读像素数，稍后统一核对可用范围。
        } else if (strcmp(arg, "--height") == 0 && i + 1 < argc) { // 主图高度与预览高度独立配置。
            opt->height = parse_u32(argv[++i]); // 主图尺寸同时决定共享内存每帧的布局。
        } else if (strcmp(arg, "--fps") == 0 && i + 1 < argc) { // 调整采集节拍，不是预览发送间隔。
            opt->target_fps = atoi(argv[++i]); // 允许读入带符号值，后续只接受 1..30 帧/s。
        } else if (strcmp(arg, "--warmup-frames") == 0 && i + 1 < argc) { // 可以调曝光收敛前丢弃的帧数。
            opt->warmup_frames = atoi(argv[++i]); // 传 0 跳过预热丢帧。
        } else if (strcmp(arg, "--jpeg-fd") == 0 && i + 1 < argc) { // 调用方可直接交给守护进程一个输出描述符。
            opt->jpeg_fd = atoi(argv[++i]); // 保存 fd 编号；负值视为未启用该出口。
        } else if (strcmp(arg, "--jpeg-quality") == 0 && i + 1 < argc) { // 配置压缩品质，不改变图像尺寸。
            opt->jpeg_quality = parse_u32(argv[++i]); // 初始化编码器时写入质量因子。
        } else if (strcmp(arg, "--preview-width") == 0 && i + 1 < argc) { // 配置 JPEG 支路的宽度。
            opt->preview_width = parse_u32(argv[++i]); // 解析后的奇数宽度稍后向下取偶数。
        } else if (strcmp(arg, "--preview-height") == 0 && i + 1 < argc) { // 配置 JPEG 支路的高度。
            opt->preview_height = parse_u32(argv[++i]); // 解析后的奇数高度稍后向下取偶数。
        } else if (strcmp(arg, "--preview-fps") == 0 && i + 1 < argc) { // 限制 JPEG 推送速度，不降低主采集帧率。
            opt->preview_fps = parse_u32(argv[++i]); // 后面用它换算相邻两次预览的最短间隔。
        } else if (strcmp(arg, "--preview-listen") == 0 && i + 1 < argc) { // 允许上位机通过 TCP 接预览。
            opt->preview_listen = parse_u32(argv[++i]); // 0 关闭监听，非零端口稍后检查范围。
        } else if (strcmp(arg, "--once") == 0) { // 支持手动抓取一帧。
            opt->once = true; // 处理第一帧后打印结果并退出。
        } else if (strcmp(arg, "--stretch") == 0) { // 允许改变宽高比以填满目标尺寸。
            opt->letterbox = false; // 让硬件不再保比例补边。
        } else if (strcmp(arg, "--letterbox") == 0) { // 可显式恢复默认的等比缩放。
            opt->letterbox = true; // 留下的空白由硬件填成背景色。
        } else if (strcmp(arg, "--mirror") == 0) { // 打开左右镜像。
            opt->mirror = true; // 同一方向设置会用于彩色、灰度和预览通道。
        } else if (strcmp(arg, "--flip") == 0) { // 打开上下翻转。
            opt->flip = true; // 由硬件调整像素方向，不在 CPU 中逐行倒图。
        } else if (strcmp(arg, "--packed-rgb") == 0) { // 需要旧交错共享内存布局时显式开启。
            opt->packed_rgb = true; // 关闭 Chn 0 的三平面 RGB 输出。
        } else if (strcmp(arg, "--help") == 0) { // 帮助不需要打开相机。
            // 输出默认值、允许范围和共享内存实际支持的最大尺寸。
            printf("Usage: drone-camera [options]\n"
                   "  --output FILE       PPM path (default: /tmp/drone-lab/latest_camera.ppm)\n"
                   "  --no-ppm            Disable PPM output\n"
                   "  --ini-dir DIR       Sensor configuration directory (default: /mnt/data)\n"
                   "  --shm-name NAME     Shared memory name; disables PPM unless --output or --once is set\n"
                   "  --width W           Capture width, 64..1920 (default: 640; SHM maximum: %u)\n"
                   "  --height H          Capture height, 64..1440 (default: 480; SHM maximum: %u)\n"
                   "  --fps N             Capture rate, 1..30 (default: 30)\n"
                   "  --warmup-frames N   Warm-up frames, 0..120 (default: 15)\n"
                   "  --jpeg-fd FD        JPEG stream file descriptor\n"
                   "  --jpeg-quality Q    JPEG quality, 10..99 (default: 50)\n"
                   "  --preview-width W   Preview width, 64..1920, rounded down to even (default: 320)\n"
                   "  --preview-height H  Preview height, 64..1440, rounded down to even (default: 240)\n"
                   "  --preview-fps N     Maximum preview rate, 1..30 (default: 10)\n"
                   "  --preview-listen PORT  TCP preview port, 0 or 1024..65535 (default: 0)\n"
                   "  --once             Capture one frame and exit\n"
                   "  --letterbox | --stretch  Preserve aspect ratio (default) or fill the frame\n"
                   "  --mirror           Mirror horizontally\n"
                   "  --flip             Flip vertically\n"
                   "  --packed-rgb       Force interleaved RGB888 instead of planar RGB888 in SHM\n"
                   "  --help             Show options\n",
                   DRONE_CAM_SHM_MAX_WIDTH, DRONE_CAM_SHM_MAX_HEIGHT); // 帮助文本从共享内存协议取最大尺寸。
            exit(0); // 已完成帮助输出，不进入硬件初始化。
        } else { // 未知选项和缺少参数值都走这里。
            fprintf(stderr, "drone-camera: invalid option '%s'\n", arg); // 指出无法识别的选项。
            return false; // 让调用方以参数错误退出。
        }
    }
    if (opt->width < 64 || opt->width > 1920 || opt->height < 64 || opt->height > 1440 || // 主图宽高限值。
        opt->target_fps < 1 || opt->target_fps > 30 || // 采集帧率必须大于零且不超过 30。
        opt->warmup_frames < 0 || opt->warmup_frames > 120 || // 只接受有限数量的预热帧。
        opt->jpeg_quality < 10 || opt->jpeg_quality > 99 || // 限定 JPEG 质量因子取值。
        opt->preview_width < 64 || opt->preview_width > 1920 || // 预览宽度限值。
        opt->preview_height < 64 || opt->preview_height > 1440 || // 预览高度限值。
        opt->preview_fps < 1 || opt->preview_fps > 30 || // 避免换算推送间隔时除零，并限制最高帧率。
        // 0 用于关闭 TCP 监听；开启时只接受 1024..65535。
        (opt->preview_listen != 0 && (opt->preview_listen < 1024 || opt->preview_listen > 65535))) {
        // 提示操作者回查尺寸、帧率、质量、预热或端口选项。
        fprintf(stderr, "drone-camera: resolution, fps, JPEG quality, warm-up count or preview port is out of range\n");
        return false; // 参数越界时不创建资源。
    }
    if (opt->shm_name[0] != '\0') { // 只有启用了共享内存才受固定槽容量限制。
        if (opt->width > DRONE_CAM_SHM_MAX_WIDTH || opt->height > DRONE_CAM_SHM_MAX_HEIGHT) { // 防止像素写过槽边界。
            fprintf(stderr, "drone-camera: shared memory requires a capture size no larger than %ux%u\n",
                    DRONE_CAM_SHM_MAX_WIDTH, DRONE_CAM_SHM_MAX_HEIGHT); // 提示共享内存槽支持的最大宽高。
            return false; // 不自动缩小采集分辨率，以免和视觉标定不一致。
        }
        if (!output_explicit && !opt->once) { // 普通连续采集可由视觉进程从共享内存直接读图。
            opt->write_ppm = false; // 默认省掉频繁写 PPM 的开销。
        }
    }
    opt->preview_width &= ~1U; // NV21 每组色度覆盖 2×2 像素，预览宽度向下取偶数。
    opt->preview_height &= ~1U; // 预览高度也向下取偶数，保证完整的 2×2 分组。
    return true; // 主图、预览和共享内存参数都已通过范围检查。
}

/* ===================== VB 物理缓冲映射与像素输出 ===================== */

/** @brief 把硬件认识的连续物理内存和本进程能读取的虚拟地址配对。 */
typedef struct {
    uint64_t phy_addr; // 硬件写入这块内存时使用的起始物理地址。
    uint32_t map_len; // 映射覆盖的字节数，解除映射和失效缓存时都要用。
    void *vir_addr; // CPU 在本进程中的读地址；NULL 表示槽内没有有效映射。
} VbMmapEntry;

#define VB_MMAP_CACHE_SLOTS 16U // 为 VB 池中反复周转的物理块保留 16 个映射槽。

static VbMmapEntry g_vb_mmaps[VB_MMAP_CACHE_SLOTS]; // 缓存地址对应关系，不缓存上一帧的数据。

/** @brief 解除单槽的 CPU 映射，不释放由 VB 池持有的物理块。 */
static void release_vb_mmap(VbMmapEntry *entry) {
    if (entry->vir_addr != NULL) { // 空槽没有地址需要交还给系统。
        (void)CVI_SYS_Munmap(entry->vir_addr, entry->map_len); // 解除此前建好的地址映射。
        *entry = (VbMmapEntry){0}; // 清除旧地址和长度，让该槽重新可用。
    }
}

/** @brief 查找或建立 VB 地址映射，并在 CPU 读取新帧前失效数据缓存。 */
static void *get_cached_vb_mmap(uint64_t phy_addr, size_t required_len) {
    if (phy_addr == 0 || required_len == 0 || required_len > UINT32_MAX) { // SDK 只接受有效地址和 32 位非零长度。
        return NULL; // 不尝试映射无效的帧缓冲。
    }
    VbMmapEntry *free_entry = NULL; // 记住第一个空槽，没找到旧映射才用它。
    VbMmapEntry *entry = NULL; // 保存命中项，避免同一物理地址映射两次。
    for (size_t index = 0; index < VB_MMAP_CACHE_SLOTS; ++index) { // 小表顺序扫即可。
        VbMmapEntry *candidate = &g_vb_mmaps[index]; // 取出一条地址对应关系。
        if (candidate->vir_addr == NULL) { // 这条记录没有有效的虚拟地址。
            if (free_entry == NULL) { // 保留最先看到的空槽。
                free_entry = candidate; // 继续往后找是否已经映射过这个物理块。
            }
        } else if (candidate->phy_addr == phy_addr) { // 同一物理块被硬件循环用来装不同帧。
            entry = candidate; // 命中后通常可直接复用 CPU 地址。
            break; // 已命中，不再扫描其余槽。
        }
    }
    if (entry == NULL) { // 首次见到此物理地址，或旧映射已经被替换。
        entry = free_entry != NULL ? free_entry : &g_vb_mmaps[0]; // 空槽优先；满表时固定替换第 0 槽。
    }
    if (entry->vir_addr == NULL || entry->phy_addr != phy_addr || entry->map_len < required_len) { // 缺失、地址不符或长度不足。
        release_vb_mmap(entry); // 有旧映射时先解除，不能沿用覆盖范围不对的地址。
        void *vir_addr = CVI_SYS_MmapCache(phy_addr, (CVI_U32)required_len); // 只在未命中时建立带缓存的页表映射。
        if (vir_addr == NULL || vir_addr == MAP_FAILED) { // 统一处理 SDK 或系统的失败标记。
            return NULL; // 告诉上层不能读取该帧。
        }
        *entry = (VbMmapEntry){phy_addr, (uint32_t)required_len, vir_addr}; // 留给此物理块的后续帧复用。
    }
    (void)CVI_SYS_IonInvalidateCache(phy_addr, entry->vir_addr, entry->map_len); // 像 DMA 接收后丢掉旧 D-Cache，让 CPU 重新读内存。
    return entry->vir_addr; // 在归还 VPSS 帧前，调用方可以用此指针读取像素。
}

/** @brief 退出时解除所有已缓存的 VB 映射，再由采集系统回收缓冲池。 */
static void release_all_vb_mmaps(void) {
    for (size_t index = 0; index < VB_MMAP_CACHE_SLOTS; ++index) { // 遍历整个固定槽表，包括空槽。
        release_vb_mmap(&g_vb_mmaps[index]); // 有映射才解除，不碰硬件缓冲的所有权。
    }
}

/** @brief 返回帧首平面的 CPU 地址和实际行跨度，覆盖到最后一行有效像素。 */
static const uint8_t *map_video_plane(const VIDEO_FRAME_S *vframe, uint32_t row_bytes,
                                      uint32_t height, uint32_t *out_stride) {
    if (row_bytes == 0 || height == 0) { // 空图或空行没有有效像素可映射。
        return NULL; // 也避免下方 height - 1 下溢。
    }
    const uint32_t stride = vframe->u32Stride[0] >= row_bytes ? vframe->u32Stride[0] : row_bytes; // 两行起点之间可能夹着对齐填充。
    const size_t needed = (size_t)stride * (height - 1U) + row_bytes; // 最后一行只需覆盖有效像素，不必读末尾填充。
    const size_t plane_len = vframe->u32Length[0]; // SDK 报告的首平面总字节数。
    *out_stride = stride; // 把跨到下一行的字节数交给上层，不让它误把填充当成像素。
    return get_cached_vb_mmap(vframe->u64PhyAddr[0], plane_len >= needed ? plane_len : needed); // 映射至少要盖住实际读取范围。
}

/** @brief 把第一平面压成无行填充的连续数组，每像素 RGB 取 3 字节、亮度 Y 取 1 字节。 */
static bool copy_video_plane(uint8_t *dst, const VIDEO_FRAME_S *vframe,
                             uint32_t width, uint32_t height, uint32_t pixel_bytes) {
    if (vframe->u32Width != width || vframe->u32Height != height) { // VPSS 实际尺寸必须和目标槽的尺寸一致。
        return false; // 尺寸不同就不拷贝，免得截断或写过目标区域。
    }
    const uint32_t row_bytes = width * pixel_bytes; // 只计算一行有效像素，不含硬件对齐字节。
    uint32_t stride; // 由映射函数返回硬件缓冲的行跨度。
    const uint8_t *src = map_video_plane(vframe, row_bytes, height, &stride); // 映射首平面并刷新 CPU 的读取视图。
    if (src == NULL) { // 没拿到可读地址，不能进入 memcpy。
        return false; // 上层会保留该平面无效的标志。
    }
    if (stride == row_bytes) { // 行与行紧挨着，可整帧拷贝。
        memcpy(dst, src, (size_t)row_bytes * height); // 只拷贝一块，不逐行调用。
    } else { // 有对齐填充时，源和目标的行起点计算方式不同。
        for (uint32_t row = 0; row < height; ++row) { // 每行从各自的起点拷有效像素。
            memcpy(dst + (size_t)row * row_bytes, src + (size_t)row * stride, row_bytes); // 源端跨过填充，目标端紧密排列。
        }
    }
    return true; // 该平面已完整拷入目标。
}

/** @brief 把三平面 RGB888_PLANAR 压成无行填充的连续 RRR...GGG...BBB... 布局。 */
static bool copy_video_rgb_planar(uint8_t *dst, const VIDEO_FRAME_S *vframe,
                                  uint32_t width, uint32_t height) {
    if (vframe->u32Width != width || vframe->u32Height != height || width == 0 || height == 0) {
        return false;
    }
    uint32_t strides[3];
    size_t lengths[3];
    for (int plane = 0; plane < 3; ++plane) {
        strides[plane] = vframe->u32Stride[plane] >= width ? vframe->u32Stride[plane] : width;
        const size_t needed = (size_t)strides[plane] * (height - 1U) + width;
        lengths[plane] = vframe->u32Length[plane] >= needed ? vframe->u32Length[plane] : needed;
    }
    const uint8_t *ptrs[3] = {NULL, NULL, NULL};
    // 三个物理平面连续时合并为一次 mmap 与缓存失效，减少 ioctl 次数。
    if (vframe->u64PhyAddr[0] != 0 &&
        vframe->u64PhyAddr[1] == vframe->u64PhyAddr[0] + lengths[0] &&
        vframe->u64PhyAddr[2] == vframe->u64PhyAddr[1] + lengths[1]) {
        const size_t total_len = lengths[0] + lengths[1] + lengths[2];
        const uint8_t *base = (const uint8_t *)get_cached_vb_mmap(vframe->u64PhyAddr[0], total_len);
        if (base == NULL) {
            return false;
        }
        ptrs[0] = base;
        ptrs[1] = base + lengths[0];
        ptrs[2] = ptrs[1] + lengths[1];
    } else {
        for (int plane = 0; plane < 3; ++plane) {
            ptrs[plane] = (const uint8_t *)get_cached_vb_mmap(vframe->u64PhyAddr[plane], lengths[plane]);
            if (ptrs[plane] == NULL) {
                return false;
            }
        }
    }
    const size_t plane_bytes = (size_t)width * height;
    for (int plane = 0; plane < 3; ++plane) {
        uint8_t *dst_plane = dst + (size_t)plane * plane_bytes;
        const uint8_t *src_plane = ptrs[plane];
        if (strides[plane] == width) {
            memcpy(dst_plane, src_plane, plane_bytes);
        } else {
            for (uint32_t row = 0; row < height; ++row) {
                memcpy(dst_plane + (size_t)row * width, src_plane + (size_t)row * strides[plane], width);
            }
        }
    }
    return true;
}

/** @brief 按帧序号填充共享内存环形槽，完成后一次性发布元数据和有效平面标志。 */
static void publish_shm_frame(DroneCameraShmRing *ring, const VIDEO_FRAME_S *rgb,
                              const VIDEO_FRAME_S *nv21, uint64_t frame_seq, uint64_t stamp_us,
                              uint32_t width, uint32_t height) {
    uint32_t slot_idx; // 写入开始函数返回环中的槽编号，提交时复用。
    DroneCameraShmSlot *slot = drone_cam_shm_write_begin(ring, frame_seq, &slot_idx); // 把槽标成写入中，读者不会把半帧当完整帧。
    uint32_t flags = 0; // 有效位从零开始，拷完一种像素格式才置对应位。
    if (rgb != NULL && rgb->enPixelFormat == PIXEL_FORMAT_RGB_888_PLANAR) {
        if (copy_video_rgb_planar(slot->rgb, rgb, width, height)) { // 三平面硬件直出，免去下游 RVV 解交错。
            flags |= DRONE_CAM_SLOT_FLAG_HAS_RGB | DRONE_CAM_SLOT_FLAG_HAS_RGB_PLANAR;
        }
    } else if (rgb != NULL && copy_video_plane(slot->rgb, rgb, width, height, 3)) { // 交错 RGB888 兼容路径。
        flags |= DRONE_CAM_SLOT_FLAG_HAS_RGB;
    }
    // NV21 的第 0 平面是硬件算好的 Y 亮度，另一个平面才放交错的 V、U 色度。
    // 只拷 Y 并去掉行尾填充，640×480 时得到 307200 字节灰度图，AprilTag 不必再从 RGB 转灰度。
    if (nv21 != NULL && copy_video_plane(slot->gray, nv21, width, height, 1)) {
        flags |= DRONE_CAM_SLOT_FLAG_HAS_GRAY; // 灰度支路没拿到帧时不置此位，已拷好的 RGB 仍可发布。
    }
    drone_cam_shm_write_commit(ring, slot_idx, frame_seq, stamp_us, width, height, flags); // 提交尺寸、序号、时间戳和可读平面。
}

/* ===================== 原子写出 P6 PPM 图像帧 ===================== */

/** @brief 写完临时 P6 PPM 文件后再替换正式路径，读者不会读到正在写入的半帧。 */
static bool write_atomic_ppm(const char *final_path, const VIDEO_FRAME_S *vframe,
                             uint64_t stamp_us, uint64_t seq) {
    char tmp_path[512]; // 临时名放在成品同一目录，方便最后用 rename 替换。
    const int n = snprintf(tmp_path, sizeof(tmp_path), "%s.new", final_path); // 先拼出临时路径，不碰现有成品。
    if (n <= 0 || (size_t)n >= sizeof(tmp_path)) { // snprintf 的返回值可识别失败和路径截断。
        return false; // 不拿被截断的路径写文件。
    }

    const uint32_t row_bytes = vframe->u32Width * 3U; // P6 PPM 每个像素占 RGB 三个字节。
    const bool is_planar = vframe->enPixelFormat == PIXEL_FORMAT_RGB_888_PLANAR;
    uint32_t stride = 0;
    const uint8_t *src = NULL;
    const uint8_t *planes[3] = {NULL, NULL, NULL};
    uint32_t plane_strides[3] = {0, 0, 0};
    if (is_planar) {
        if (vframe->u32Width == 0 || vframe->u32Height == 0) {
            return false;
        }
        for (int p = 0; p < 3; ++p) {
            plane_strides[p] = vframe->u32Stride[p] >= vframe->u32Width ? vframe->u32Stride[p] : vframe->u32Width;
            const size_t needed = (size_t)plane_strides[p] * (vframe->u32Height - 1U) + vframe->u32Width;
            const size_t len = vframe->u32Length[p] >= needed ? vframe->u32Length[p] : needed;
            planes[p] = (const uint8_t *)get_cached_vb_mmap(vframe->u64PhyAddr[p], len);
            if (planes[p] == NULL) {
                return false;
            }
        }
    } else {
        src = map_video_plane(vframe, row_bytes, vframe->u32Height, &stride); // 在取像素前失效 CPU 缓存。
        if (src == NULL) { // 不能读取当前硬件缓冲。
            return false; // 保留上一份完整 PPM，不创建本帧的临时文件。
        }
    }

    FILE *fp = fopen(tmp_path, "wb"); // 像素区是二进制，不能按文本写入。
    if (fp == NULL) { // 例如输出目录不存在或不可写。
        return false; // 由调用方输出路径和错误。
    }

    // P6 头部记录尺寸和最大像素值 255，并用注释字段携带时间戳和帧序号。
    bool ok = fprintf(fp, "P6\n# timestamp_us=%" PRIu64 "\n# frame_seq=%" PRIu64 "\n%u %u\n255\n",
                      stamp_us, seq, vframe->u32Width, vframe->u32Height) > 0; // 按 P6 的顺序先宽后高。
    if (ok) { // 只有文件头写成功才继续写像素。
        if (is_planar) {
            uint8_t *row_buf = (uint8_t *)malloc(row_bytes);
            if (row_buf == NULL) {
                ok = false;
            } else {
                for (uint32_t y = 0; y < vframe->u32Height; ++y) {
                    const uint8_t *pr = planes[0] + (size_t)y * plane_strides[0];
                    const uint8_t *pg = planes[1] + (size_t)y * plane_strides[1];
                    const uint8_t *pb = planes[2] + (size_t)y * plane_strides[2];
                    for (uint32_t x = 0; x < vframe->u32Width; ++x) {
                        row_buf[(size_t)x * 3U] = pr[x];
                        row_buf[(size_t)x * 3U + 1U] = pg[x];
                        row_buf[(size_t)x * 3U + 2U] = pb[x];
                    }
                    if (fwrite(row_buf, 1, row_bytes, fp) != row_bytes) {
                        ok = false;
                        break;
                    }
                }
                free(row_buf);
            }
        } else if (stride == row_bytes) { // 紧密排列的图像可一次写完。
            const size_t total_rgb = (size_t)row_bytes * (size_t)vframe->u32Height; // 彩图负载总字节数。
            ok = fwrite(src, 1, total_rgb, fp) == total_rgb; // 短写也算失败，不能换掉原文件。
        } else { // PPM 没有用于保存行对齐填充的字段。
            for (uint32_t y = 0; y < vframe->u32Height; ++y) { // 用实际跨度定位每行开头。
                if (fwrite(src + (size_t)y * stride, 1, row_bytes, fp) != row_bytes) { // 每行只写有效像素。
                    ok = false; // 不发布像素数据不完整的文件。
                    break; // 已知失败，不再继续写剩余行。
                }
            }
        }
    }

    if (fclose(fp) != 0) { // 关闭文件还会写出 stdio 缓冲，此时也可能报错。
        ok = false; // 关闭失败同样不能替换成品。
    }
    if (!ok) { // 头部、像素或关闭任一步失败。
        unlink(tmp_path); // 删除不完整的临时文件。
        return false; // 上层记录输出失败。
    }
    if (rename(tmp_path, final_path) != 0) { // 让正式路径一次切到刚写完的完整文件。
        unlink(tmp_path); // 替换失败也清理临时文件。
        return false; // 不把临时文件误当作发布成功。
    }
    return true; // 读者从正式路径可以打开新帧。
}

/* ===================== 非阻塞 TCP 预览与 JPEG 帧发送 ===================== */

/** @brief 在保留原有文件状态标志的前提下打开非阻塞模式。 */
static bool set_nonblocking(int fd) {
    const int flags = fcntl(fd, F_GETFL); // 先读已有标志，免得配置时覆盖调用方设置。
    return flags >= 0 && fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0; // 套接字或管道暂不可读写时立即返回，由循环决定是否重试。
}

/** @brief 创建 IPv4 TCP 预览监听；无待接连接时 accept 不等待。 */
static int open_preview_listener(uint32_t port) {
    const int listen_fd = socket(AF_INET, SOCK_STREAM, 0); // IPv4 字节流套接字使用 TCP，负责有序传输。
    if (listen_fd < 0) { // 套接字没有创建成功。
        return -1; // 这里没有资源需要释放，保留系统错误。
    }
    const int enabled = 1; // setsockopt 用非零整数开启布尔选项。
    const struct sockaddr_in addr = { // 监听端点由地址族、端口和本机地址组成。
        .sin_family = AF_INET, // 监听 IPv4，和 socket 的地址族一致。
        .sin_port = htons((uint16_t)port), // TCP 端口按网络字节序保存。
        .sin_addr.s_addr = htonl(INADDR_ANY), // 不绑死某个网卡地址，让上位机可从任一本机 IPv4 接口连接。
    };
    if (setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled)) != 0 || // 重启时允许重绑残留连接的本地地址。
        !set_nonblocking(listen_fd) || // 无新客户端时不能让采集循环卡在 accept。
        bind(listen_fd, (const struct sockaddr *)&addr, sizeof(addr)) != 0 || // 将套接字占用到配置的端口。
        listen(listen_fd, 2) != 0) { // 开始接入，等待 accept 的连接队列长度请求为 2。
        const int error = errno; // 先留住真正导致建监听失败的错误。
        close(listen_fd); // 回收只完成了部分配置的套接字。
        errno = error; // 避免 close 改写错误原因。
        return -1; // 由主流程报监听失败并清理。
    }
    return listen_fd; // 主循环用该描述符检查新连接。
}

/** @brief 关闭当前 TCP 预览客户端并清空连接状态。 */
static void close_preview_client(int *client_fd) {
    close(*client_fd); // 丢弃这个连接，不把半帧留给下一个客户端。
    *client_fd = -1; // 主循环看到负值就不再向这个 fd 送预览。
}

/** @brief 不等待地接入新客户端、替换旧客户端，并检测当前客户端是否断开。 */
static void poll_preview_client(int listen_fd, int *client_fd) {
    const int new_fd = accept(listen_fd, NULL, NULL); // 不需要对端地址；没有待接连接时非阻塞返回。
    if (new_fd >= 0) { // 监听描述符仍保留，new_fd 单独对应这条客户端连接。
        if (set_nonblocking(new_fd)) { // 新套接字单独设置，确保 read/writev 不会一直等。
            const int enabled = 1; // 打开 TCP_NODELAY。
            const int sndbuf = 131072; // 向内核请求 128 KiB 发送缓冲，能暂存短时积压的 JPEG 数据。
            (void)setsockopt(new_fd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled)); // 不等多个小包凑满才发，减少预览延迟。
            (void)setsockopt(new_fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf)); // 由内核决定最终缓冲大小。
            if (*client_fd >= 0) { // 同一时刻只保留一个预览客户端。
                close_preview_client(client_fd); // 新连接接管时先关闭旧连接。
            }
            *client_fd = new_fd; // 后续 JPEG 帧发到刚接入的客户端。
        } else { // 不能设成非阻塞就不接受其接管。
            close(new_fd); // 关闭新套接字，原客户端不受影响。
        }
    }
    if (*client_fd < 0) { // 当前没有可检查的连接。
        return; // 主循环仍可采集并发布共享内存。
    }
    struct pollfd pfd = {.fd = *client_fd, .events = POLLIN}; // 可读既可能是收到数据，也可能是对端关闭后出现 EOF。
    if (poll(&pfd, 1, 0) <= 0) { // 超时设为 0，只查当前状态。
        return; // 本轮没有可处理事件或查询被中断。
    }
    if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) { // 挂断、套接字错误或描述符已无效。
        close_preview_client(client_fd); // 不再向有故障的连接发下一帧。
    } else if (pfd.revents & POLLIN) { // 用实际 read 区分数据、暂时不可读和对端关闭。
        uint8_t incoming[256]; // 预览只单向发图，此缓冲用来读走并丢弃客户端传来的少量字节。
        const ssize_t count = read(*client_fd, incoming, sizeof(incoming)); // 非阻塞试读，最多处理 256 字节。
        if (count == 0 || (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) { // EOF 或不可恢复错误。
            close_preview_client(client_fd); // 暂时无数据或被信号打断不算断线。
        }
    }
}

/** @brief 把多个内存片段作为一帧写出；短写时续写余量，超时后由调用方关闭输出。 */
static bool write_frame_nonblocking(int fd, struct iovec *parts, size_t part_count) {
    const uint64_t deadline_us = now_monotonic_us() + 15000ULL; // 单帧网络写入最多给 15 ms，不包含硬件编码。
    struct pollfd pfd = {.fd = fd, .events = POLLOUT}; // 短写或拥塞后只等发送缓冲重新有空间。
    while (part_count > 0 && g_running && now_monotonic_us() < deadline_us) { // 有剩余片段且未超时、未收到退出信号。
        const int batch_count = (int)(part_count <= 16U ? part_count : 16U); // 单次系统调用最多提交 16 个片段。
        ssize_t written = writev(fd, parts, batch_count); // 像 DMA 的分散聚集：帧头和 JPEG 各包不必先拷成一整块。
        if (written > 0) { // 已经发出的字节下次不能再发。
            while (part_count > 0 && (size_t)written >= parts[0].iov_len) { // 一次 writev 可能写完多个片段。
                written -= (ssize_t)parts[0].iov_len; // 扣掉当前片段，剩余字节可能落在下一段中。
                ++parts; // 指向第一个尚未写完的片段。
                --part_count; // 把已完整写出的片段从列表中划掉。
            }
            if (part_count == 0) { // 到这里才表示帧头和整张 JPEG 都已交给内核。
                return true; // 本帧写完，保留连接。
            }
            parts[0].iov_base = (uint8_t *)parts[0].iov_base + written; // 若停在片段中间，下次从未发出的字节继续。
            parts[0].iov_len -= (size_t)written; // 同步缩小该片段的待发长度。
        } else if (written == 0 || (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK)) { // 无写入进展或不可重试错误。
            return false; // 未完成帧不能接着发下一帧，否则接收端会读乱长度。
        }

        const uint64_t now_us = now_monotonic_us(); // 计算本帧还剩多少等待预算。
        if (now_us >= deadline_us) { // 时间用完后不再进入 poll。
            return false; // 让上层回收慢连接。
        }
        const int timeout_ms = (int)((deadline_us - now_us) / 1000ULL); // poll 的单位是 ms，向下取整不主动延长预算。
        const int ready = poll(&pfd, 1, timeout_ms); // 等少量时间再写，比循环空转省 CPU。
        if ((ready <= 0 && !(ready < 0 && errno == EINTR)) || // 超时和非信号错误都退出；信号中断可回到循环顶部检查。
            (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) { // 发现挂断或描述符失效，不再续写。
            return false; // 告知调用方输出没能完整送出。
        }
    }
    return false; // 超出时间预算或退出时仍有剩余片段。
}

/* ===================== 硬件 VENC JPEG 编码 ===================== */

/** @brief 按预览尺寸创建硬件 JPEG 通道，设置质量并准备接收后续手动提交的帧。 */
static bool init_jpeg_venc(VENC_CHN venc_chn, uint32_t width, uint32_t height, uint32_t quality) {
    VENC_CHN_ATTR_S attr; // SDK 用这份属性描述编码器的输入和码流输出方式。
    memset(&attr, 0, sizeof(attr)); // 未配置的字段保持为零，避免栈中旧数据变成硬件选项。
    attr.stVencAttr.enType = PT_JPEG; // 每张图独立压缩成 JPEG，不建立视频的前后帧依赖。
    attr.stVencAttr.u32MaxPicWidth = width; // 最大输入宽度只需容纳本次配置的预览尺寸。
    attr.stVencAttr.u32MaxPicHeight = height; // 最大输入高度同样按预览尺寸申请。
    attr.stVencAttr.u32BufSize = width * height * 2U; // 按尺寸给编码码流预留缓冲，单位字节。
    attr.stVencAttr.u32Profile = 0; // 使用 SDK 的默认编码档位。
    attr.stVencAttr.bByFrame = CVI_TRUE; // 以完整图片为单位取码流，一张图可以包含多个包。
    attr.stVencAttr.u32PicWidth = width; // 正常送进编码器的每帧宽度，单位 px。
    attr.stVencAttr.u32PicHeight = height; // 正常送进编码器的每帧高度，单位 px。
    attr.stVencAttr.bSingleCore = CVI_FALSE; // 不要求 SDK 强制使用单个硬件编码核心。
    attr.stVencAttr.bEsBufQueueEn = CVI_FALSE; // 不启用额外的原始编码码流缓冲队列。
    attr.stVencAttr.bIsoSendFrmEn = CVI_FALSE; // 不启用 SDK 的送帧与取码流隔离模式。
    attr.stVencAttr.stAttrJpege.bSupportDCF = CVI_FALSE; // 网络预览不需要数码相机文件格式 DCF 的支持。
    attr.stVencAttr.stAttrJpege.enReceiveMode = VENC_PIC_RECEIVE_SINGLE; // 每次主动送来一张图，按单图接收。

    if (CVI_VENC_CreateChn(venc_chn, &attr) != CVI_SUCCESS) { // 让 SDK 分配硬件通道及其缓冲。
        return false; // 通道没建好，不能设置质量或开始收帧。
    }

    VENC_JPEG_PARAM_S jpg_param; // JPEG 质量和量化等参数由通道单独管理。
    memset(&jpg_param, 0, sizeof(jpg_param)); // 给 SDK 返回参数准备一份清零的结构。
    if (CVI_VENC_GetJpegParam(venc_chn, &jpg_param) == CVI_SUCCESS) { // 先保留 SDK 已设置的其他编码参数。
        jpg_param.u32Qfactor = quality; // 只替换命令行指定的 JPEG 质量因子。
        (void)CVI_VENC_SetJpegParam(venc_chn, &jpg_param); // 尝试应用质量设置，失败不阻止通道接收图片。
    }

    VENC_RECV_PIC_PARAM_S recv_param; // 配置通道在启动后可接收多少张图片。
    memset(&recv_param, 0, sizeof(recv_param)); // 保留接收配置的默认项。
    recv_param.s32RecvPicNum = -1; // 不限制总帧数，但没有 SendFrame 就不会编码下一张。
    if (CVI_VENC_StartRecvFrame(venc_chn, &recv_param) != CVI_SUCCESS) { // 打开接收入口，之后可按需送帧。
        CVI_VENC_DestroyChn(venc_chn); // 入口没能打开，撤销已创建的通道。
        return false; // 上层不把该通道标为已启动。
    }
    return true; // 编码器可用，尚未编码任何图像。
}

/** @brief 硬件压缩单张 NV21，并把 DJPG 帧头和现成的 JPEG 数据包连续送到输出。 */
static bool encode_and_stream_jpeg(VENC_CHN venc_chn, const VIDEO_FRAME_INFO_S *nv21_frame,
                                   int out_fd, uint64_t seq, uint32_t cam_fps_x10) {
    if (CVI_VENC_SendFrame(venc_chn, nv21_frame, 80) != CVI_SUCCESS) { // 像给 DMA 交缓冲描述符，直接送硬件帧，等待上限为 80 ms。
        return true; // 本帧编码没提交成功，只跳过预览，不把连接判死。
    }

    VENC_CHN_STATUS_S status; // 用于查询下一张 JPEG 需要多少个包描述项。
    memset(&status, 0, sizeof(status)); // 清掉旧包数再向 SDK 查询。
    if (CVI_VENC_QueryStatus(venc_chn, &status) != CVI_SUCCESS || status.u32CurPacks == 0) { // 尚未拿到有效的包数。
        status.u32CurPacks = 4; // 先用四个描述项尝试取流。
    }

    VENC_PACK_S stack_packs[8]; // 小图通常不需要超过八个包描述，优先用栈避免反复分配。
    VENC_STREAM_S stream; // SDK 返回 JPEG 各包的地址、长度和数据偏移。
    memset(&stream, 0, sizeof(stream)); // 清空上次取流可能留下的字段。
    // 包数超过栈容量才分配更大的描述表；JPEG 数据本身仍由 SDK 持有。
    stream.pstPack = status.u32CurPacks <= 8 ? stack_packs : (VENC_PACK_S *)calloc(status.u32CurPacks, sizeof(VENC_PACK_S));
    if (stream.pstPack == NULL) { // 无法准备足够的包描述项。
        return true; // 内存不足时跳过该预览，连接还可以用。
    }

    bool output_alive = true; // 此返回值描述输出是否仍可用，不表示每张图都编码成功。
    if (CVI_VENC_GetStream(venc_chn, &stream, 120) == CVI_SUCCESS) { // 至多等 120 ms，成功时持有各包直到归还。
        uint32_t total_bytes = 0; // 帧头要告诉接收端后面拼出一张 JPEG 需要读多少字节。
        for (CVI_U32 i = 0; i < stream.u32PackCount; ++i) { // 一张 JPEG 可能被编码器拆成多包。
            if (stream.pstPack[i].u32Len > stream.pstPack[i].u32Offset) { // 偏移前的数据不是 JPEG 负载，空包不算。
                total_bytes += stream.pstPack[i].u32Len - stream.pstPack[i].u32Offset; // 只累加该包的有效字节。
            }
        }
        if (total_bytes > 0) { // 有完整的非空负载才组织这一帧的发送片段。
            uint8_t header[20]; // 固定 20 字节；直接拷整数在 SG2002 上得到小端字段。
            memcpy(header, "DJPG", 4); // 前四字节是协议标记，帮助上位机识别帧头。
            memcpy(header + 4, &total_bytes, 4); // 4 字节 JPEG 长度，不含帧头。
            memcpy(header + 8, &seq, 8); // 8 字节采集序号，预览限帧时允许跳号。
            memcpy(header + 16, &cam_fps_x10, 4); // 4 字节采集帧率 ×10，例如 297 表示 29.7 帧/s。
            struct iovec stack_parts[9]; // 栈上可放一个帧头和八个 JPEG 包地址。
            struct iovec *parts = stream.u32PackCount <= 8 ? stack_parts : // 常见小图不用申请堆内存。
                calloc((size_t)stream.u32PackCount + 1U, sizeof(*parts)); // 大图按实际包数分配，另留一个帧头位置。
            if (parts != NULL) { // 描述表就绪才开始组装。
                size_t part_count = 1; // 第一段固定给帧头，负载从第二段开始。
                parts[0] = (struct iovec){header, sizeof(header)}; // 先让上位机知道后面要读多少字节。
                for (CVI_U32 index = 0; index < stream.u32PackCount; ++index) { // 保持硬件返回的 JPEG 包顺序。
                    const VENC_PACK_S *pack = &stream.pstPack[index]; // 直接引用编码器缓冲，不拷成临时大块。
                    if (pack->u32Len > pack->u32Offset) { // 跳过没有有效负载的包。
                        parts[part_count++] = (struct iovec){ // 把这段数据加入分散聚集发送表。
                            pack->pu8Addr + pack->u32Offset, pack->u32Len - pack->u32Offset // 从有效数据起点发到包末。
                        };
                    }
                }
                output_alive = write_frame_nonblocking(out_fd, parts, part_count); // 发送必须在 SDK 回收码流之前完成。
                if (parts != stack_parts) { // 只有超过八包时才用到了堆内存。
                    free(parts); // 只释放本次申请的片段描述表。
                }
            }
        }
        CVI_VENC_ReleaseStream(venc_chn, &stream); // 不论发送结果，都归还编码器的 JPEG 负载缓冲。
    }

    if (stream.pstPack != stack_packs) { // 栈上的描述数组不需要也不能 free。
        free(stream.pstPack); // 回收按需申请的包描述表。
    }
    return output_alive; // 只有网络写失败才通知调用方关闭当前输出。
}

/* ===================== CVI VI + ISP + VPSS + VENC 主流程 ===================== */

/** @brief 区分传感器/系统失败和可尝试关闭独立预览通道的 VPSS 失败。 */
typedef enum {
    CAPTURE_START_OK, // 视频输入和配置的缩放通道已经启动。
    CAPTURE_START_ERROR, // 系统缓冲池或相机输入启动失败。
    CAPTURE_START_VPSS_ERROR, // 缩放分流器启动失败，主流程可尝试去掉 Chn 2 后重启。
} CaptureStartResult;

/** @brief 给一种帧尺寸和像素格式预留三个连续物理缓冲块，返回池编号。 */
static VB_POOL add_vb_pool(VB_CONFIG_S *vb_conf, uint32_t width, uint32_t height,
                           PIXEL_FORMAT_E pixel_format) {
    const VB_POOL pool = vb_conf->u32MaxPoolCnt++; // 取下一个池编号，同时告诉 SDK 总池数加一。
    vb_conf->astCommPool[pool].u32BlkSize = COMMON_GetPicBufferSize( // 容量要覆盖全部平面和硬件要求的行对齐。
        width, height, pixel_format, DATA_BITWIDTH_8, COMPRESS_MODE_NONE, DEFAULT_ALIGN); // 按 8 位、不压缩、默认对齐计算。
    vb_conf->astCommPool[pool].u32BlkCnt = 3; // 像多缓冲 DMA，让硬件写帧与应用取帧可以错开。
    vb_conf->astCommPool[pool].enRemapMode = VB_REMAP_MODE_CACHED; // CPU 可走缓存读像素，读新帧前要显式失效缓存。
    return pool; // 对应的 VPSS 通道用这个编号绑定自己的帧缓冲池。
}

/** @brief 停止传感器采集与 ISP，再让 SDK 释放系统和公共缓冲池。 */
static void stop_capture_pipeline(SAMPLE_VI_CONFIG_S *vi_cfg) {
    SAMPLE_COMM_VI_DestroyIsp(vi_cfg); // 先停图像处理，不再消费视频输入。
    SAMPLE_COMM_VI_DestroyVi(vi_cfg); // 再关闭 VI 采集链路。
    SAMPLE_COMM_SYS_Exit(); // 各模块都停止后回收公共 VB 池和系统资源。
}

/** @brief 停掉缩放组并关闭确实已打开的输出通道，可以清理只启动到一半的组。 */
static void stop_vpss_pipeline(VPSS_GRP vpss_grp, const CVI_BOOL *chn_enable) {
    (void)CVI_VPSS_StopGrp(vpss_grp); // 先停止接收和处理新帧。
    for (VPSS_CHN chn = 0; chn < VPSS_MAX_PHY_CHN_NUM; ++chn) { // 查看每个硬件输出通道的启用状态。
        if (chn_enable[chn]) { // 从未启用的通道不需要关闭。
            (void)CVI_VPSS_DisableChn(vpss_grp, chn); // 停止此通道输出，释放它持有的帧。
        }
    }
    (void)CVI_VPSS_DestroyGrp(vpss_grp); // 最后销毁整组，结束这次缩放配置。
}

/** @brief 先备好物理帧池，再启动感光芯片、VI/ISP 和启用的 VPSS 输出通道。 */
static CaptureStartResult start_capture_pipeline(SAMPLE_VI_CONFIG_S *vi_cfg, VPSS_GRP vpss_grp,
                                                  const CVI_BOOL *chn_enable,
                                                  const VPSS_GRP_ATTR_S *grp_attr,
                                                  const VPSS_CHN_ATTR_S *chn_attr, int target_fps) {
    _Static_assert(VB_MAX_COMM_POOLS >= 4, "VPSS capture requires up to four VB pools"); // 最多一组输入池加三组输出池。
    VB_CONFIG_S vb_conf = {0}; // 先建配置表，SDK 初始化时统一分配物理内存。
    (void)add_vb_pool(&vb_conf, grp_attr->u32MaxW, grp_attr->u32MaxH, SAMPLE_PIXEL_FORMAT); // 按传感器画幅为 VI 输出备池。
    VB_POOL chn_pool[VPSS_MAX_PHY_CHN_NUM]; // 记住每个启用通道的池编号，便于后面逐路绑定。
    for (VPSS_CHN chn = 0; chn < VPSS_MAX_PHY_CHN_NUM; ++chn) { // 输出尺寸和格式不同，分别算缓冲容量。
        if (chn_enable[chn]) { // 不给未启用的通道预留内存。
            chn_pool[chn] = add_vb_pool(&vb_conf, chn_attr[chn].u32Width, // 用该路输出宽度，而不是传感器原始宽度。
                                       chn_attr[chn].u32Height, chn_attr[chn].enPixelFormat); // 高度和像素格式一起决定所需字节数。
        }
    }
    if (SAMPLE_COMM_SYS_Init(&vb_conf) != CVI_SUCCESS) { // 初始化媒体系统，同时建立 VB 公共池。
        fprintf(stderr, "drone-camera: SAMPLE_COMM_SYS_Init failed\n"); // 标明出错阶段，以便检查媒体驱动和内存池。
        return CAPTURE_START_ERROR; // 系统没准备好，不启动相机。
    }
    if (SAMPLE_PLAT_VI_INIT(vi_cfg) != CVI_SUCCESS) { // 按 INI 启动感光芯片、MIPI 接收和 VI/ISP。
        fprintf(stderr, "drone-camera: SAMPLE_PLAT_VI_INIT failed (check camera ribbon cable)\n"); // 提示检查相机排线和采集初始化。
        SAMPLE_COMM_SYS_Exit(); // 输入没启动起来，先归还已分配的公共池。
        return CAPTURE_START_ERROR; // 关预览通道无法解决输入失败。
    }

    ISP_PUB_ATTR_S pub_attr; // 保留 ISP 的当前画幅和其他公共配置，只调整帧率。
    if (CVI_ISP_GetPubAttr(0, &pub_attr) == CVI_SUCCESS) { // 读第 0 路 ISP 的现有属性。
        pub_attr.f32FrameRate = (CVI_FLOAT)target_fps; // 当前 GC4653 模式默认 25 Hz，这里请求使用采集参数指定的频率。
        (void)CVI_ISP_SetPubAttr(0, &pub_attr); // 交给 SDK 应用；没有把设置失败作为启动失败。
    }
    if (CVI_VPSS_CreateGrp(vpss_grp, grp_attr) != CVI_SUCCESS) { // 建立一组缩放处理，所有输出共享同一输入。
        stop_capture_pipeline(vi_cfg); // 组没建成，只回收已启动的输入和系统。
        return CAPTURE_START_VPSS_ERROR; // 保留失败类型，供主流程判断是否去掉独立预览支路。
    }

    CVI_BOOL active_chn[VPSS_MAX_PHY_CHN_NUM] = {0}; // 记录真正启用成功的通道，和期望启用的配置区分开。
    if (CVI_VPSS_ResetGrp(vpss_grp) != CVI_SUCCESS) { // 进入通道配置前让组处于干净状态。
        goto vpss_failure; // 组已创建，要走统一的组清理。
    }
    for (VPSS_CHN chn = 0; chn < VPSS_MAX_PHY_CHN_NUM; ++chn) { // 逐路配置硬件输出。
        if (!chn_enable[chn]) { // 该路没有消费者，不用启动。
            continue; // 留给下一通道。
        }
        if (CVI_VPSS_SetChnAttr(vpss_grp, chn, &chn_attr[chn]) != CVI_SUCCESS || // 先给硬件通道写尺寸、格式和方向。
            CVI_VPSS_EnableChn(vpss_grp, chn) != CVI_SUCCESS) { // 属性有效后才打开这一路。
            goto vpss_failure; // 不留只启用了一部分的流水线继续运行。
        }
        active_chn[chn] = CVI_TRUE; // 后续失败时需要关闭此通道。
    }
    if (CVI_VPSS_StartGrp(vpss_grp) != CVI_SUCCESS) { // 子通道配置齐了才启动整组。
        goto vpss_failure; // 撤销前面已经启用的通道和采集资源。
    }
    for (VPSS_CHN chn = 0; chn < VPSS_MAX_PHY_CHN_NUM; ++chn) { // 整组启动后将预留的帧池分配给各路输出。
        if (chn_enable[chn] && // 未启用的通道没有分配池，因此不会访问它的 chn_pool。
            CVI_VPSS_AttachVbPool(vpss_grp, chn, chn_pool[chn]) != CVI_SUCCESS) { // 如同给 DMA 通道指定自己的缓冲区。
            goto vpss_failure; // 不让任何一路在帧池未绑定的情况下继续。
        }
    }
    return CAPTURE_START_OK; // 输入、缩放组和帧池已经就绪，之后由主流程绑定 VI 到组输入。

vpss_failure: // 缩放组创建后，所有失败路径汇合在这里。
    stop_vpss_pipeline(vpss_grp, active_chn); // 先停缩放组，再释放给它供帧的输入系统。
    stop_capture_pipeline(vi_cfg); // 回收 VI、ISP 和各路公共池，允许完整重试。
    return CAPTURE_START_VPSS_ERROR; // 通知主流程是硬件分流部分没能准备好。
}

/** @brief 取出并归还一帧，不读取像素；用于预热或清掉通道积压。 */
static void drain_vpss_channel(VPSS_GRP vpss_grp, VPSS_CHN chn, CVI_S32 timeout_ms) {
    VIDEO_FRAME_INFO_S frame = {0}; // 只接收描述符，不创建 CPU 图像缓冲。
    if (CVI_VPSS_GetChnFrame(vpss_grp, chn, &frame, timeout_ms) == CVI_SUCCESS) { // 有帧才会取得需要归还的 VB 块。
        (void)CVI_VPSS_ReleaseChnFrame(vpss_grp, chn, &frame); // 把块交回通道，硬件才能用它继续写后续帧。
    }
}

/* ===================== 进程启动与输出资源 ===================== */

/** @brief 配置相机和各路输出，持续取帧、发布、按需预览，最后释放已取得的资源。 */
int main(int argc, char **argv) {
    CameraCliOptions opt; // 启动参数一次解析，整个采集过程使用相同的尺寸和方向。
    if (!parse_cli(argc, argv, &opt)) { // 参数不合法时还没有打开任何硬件。
        return 2; // 用退出码区分启动参数或路径问题。
    }

    signal(SIGPIPE, SIG_IGN); // 客户端断开时让 writev 报错，不让 SIGPIPE 杀掉采集进程。

    if (opt.jpeg_fd >= 0 && !set_nonblocking(opt.jpeg_fd)) { // 调用方传入的输出也不能卡住采集。
        fprintf(stderr, "drone-camera: cannot configure JPEG fd %d: %s\n",
                opt.jpeg_fd, strerror(errno)); // 记录出错的描述符和系统原因。
        return 2; // 未能配置非阻塞输出，不继续启动。
    }

    const int lock_fd = open("/tmp/drone-camera.lock", O_CREAT | O_RDWR, 0600); // 锁文件只允许当前用户读写。
    if (lock_fd < 0 || flock(lock_fd, LOCK_EX | LOCK_NB) != 0) { // 取独占锁；相机被占用时立即退出，不等另一进程。
        fprintf(stderr, "drone-camera: another instance already holds /tmp/drone-camera.lock\n"); // 输出锁路径便于排查占用。
        if (lock_fd >= 0) { // open 成功但 flock 失败时才有描述符需要关闭。
            close(lock_fd); // 回收描述符，不持有失败的占用请求。
        }
        return 3; // 不能独占相机，不碰 SDK 的全局媒体资源。
    }

    char abs_output[512] = ""; // 后面要切换工作目录，所以这里提前准备绝对输出路径。
    if (opt.write_ppm || opt.once) { // 文件输出和单帧结果都需要显示路径。
        if (opt.output_path[0] == '/') { // 绝对路径不受 chdir 影响。
            snprintf(abs_output, sizeof(abs_output), "%s", opt.output_path); // 原样保留调用方指定的绝对位置。
        } else { // 相对路径应相对于启动者的目录，而不是 SDK 的配置目录。
            char cwd[256]; // 暂存切换之前的工作目录。
            if (getcwd(cwd, sizeof(cwd)) == NULL) { // 无法解析相对输出路径时不继续。
                close(lock_fd); // 释放相机独占锁，允许下次重新启动。
                return 2; // 报启动路径问题。
            }
            snprintf(abs_output, sizeof(abs_output), "%s/%s", cwd, opt.output_path); // 把相对路径锚定到启动目录。
        }
    }

    if (chdir(opt.ini_dir) != 0) { // SDK 会在当前目录下找 sensor_cfg.ini。
        fprintf(stderr, "drone-camera: cannot chdir to %s: %s\n", opt.ini_dir, strerror(errno)); // 提示目录和系统错误。
        close(lock_fd); // 还未初始化硬件，只需释放进程锁。
        return 2; // 让调用方检查配置目录。
    }

    LOG_LEVEL_CONF_S log_conf; // SDK 日志筛选参数。
    log_conf.enModId = CVI_ID_LOG; // 配置 SDK 统一的日志模块。
    log_conf.s32Level = CVI_DBG_ERR; // 日志筛到错误级别，不让日常驱动输出淹没运行信息。
    CVI_LOG_SetLevelConf(&log_conf); // 在启动各媒体模块前应用日志级别。

    SAMPLE_INI_CFG_S ini_cfg; // 暂存 INI 里的感光芯片型号、设备数量等启动参数。
    SAMPLE_VI_CONFIG_S vi_cfg; // 保存 SDK 真正用来启停 VI 和 ISP 的配置。
    memset(&ini_cfg, 0, sizeof(ini_cfg)); // 未解析到的字段从零开始。
    memset(&vi_cfg, 0, sizeof(vi_cfg)); // 避免未配置的输入字段带入栈中旧数据。

    SAMPLE_COMM_VI_ParseIni(&ini_cfg); // 从工作目录加载感光芯片和视频输入参数。
    if (ini_cfg.devNum <= 0) { // 没有解析出可用的输入设备。
        fprintf(stderr, "drone-camera: failed to parse sensor_cfg.ini in %s\n", opt.ini_dir); // 给出缺少或无效配置的目录。
        close(lock_fd); // 尚未启动相机，释放独占锁即可。
        return 4; // 标明是感光芯片配置或识别失败。
    }
    CVI_VI_SetDevNum(ini_cfg.devNum); // 告诉 SDK 本次要配置多少个视频输入设备。
    if (SAMPLE_COMM_VI_IniToViCfg(&ini_cfg, &vi_cfg) != CVI_SUCCESS) { // 把 INI 参数转成硬件初始化需要的结构。
        fprintf(stderr, "drone-camera: SAMPLE_COMM_VI_IniToViCfg failed\n"); // 区分配置已读取但无法转换的情况。
        close(lock_fd); // 不占着锁退出。
        return 4; // 给调用方返回感光芯片配置错误。
    }

    PIC_SIZE_E pic_size; // SDK 用枚举表示感光芯片当前模式的画幅。
    SIZE_S sns_size; // 把画幅换成像素宽高，以便计算 VI 缓冲和 VPSS 输入上限。
    if (SAMPLE_COMM_VI_GetSizeBySensor(ini_cfg.enSnsType[0], &pic_size) != CVI_SUCCESS || // 查询第 0 个感光芯片的画幅。
        SAMPLE_COMM_SYS_GetPicSize(pic_size, &sns_size) != CVI_SUCCESS) { // 根据画幅枚举取实际宽高。
        fprintf(stderr, "drone-camera: failed to query sensor frame size\n"); // 不用猜测尺寸，报出查询失败。
        close(lock_fd); // 退出前把相机使用权交还。
        return 4; // 尺寸未知就不能安全地分配帧池。
    }

    struct sigaction sa; // Ctrl+C 和服务停止都走同一条清理路径。
    memset(&sa, 0, sizeof(sa)); // 使用零值的默认信号处理选项。
    sa.sa_handler = handle_signal; // 信号回调只翻转运行标志。
    sigemptyset(&sa.sa_mask); // 不额外屏蔽其他信号。
    sigaction(SIGINT, &sa, NULL); // 终端 Ctrl+C 通知循环退出。
    sigaction(SIGTERM, &sa, NULL); // 服务管理器发送停止信号时也走正常清理。

    const bool use_shm = opt.shm_name[0] != '\0'; // 有名称才建共享内存供视觉进程读取。
    const bool need_rgb = opt.write_ppm || use_shm; // PPM 和共享内存彩图都使用 Chn 0。
    const bool use_preview = opt.jpeg_fd >= 0 || opt.preview_listen > 0; // 有输出 fd 或监听端口才准备预览。
    bool preview_uses_chn2 = use_preview && // 只有启用预览才考虑独立缩放支路。
        (opt.preview_width != opt.width || opt.preview_height != opt.height); // 预览与主图同尺寸时复用 Chn 1。
    bool need_gray_or_yuv_main = use_shm || (use_preview && !preview_uses_chn2); // Chn 1 为灰度或同尺寸 JPEG 提供 NV21。

    int exit_code = 0; // 正常退出保持为零；各失败路径写入对应的退出码。
    int shm_fd = -1; // 共享内存对象未打开，清理时不 close。
    int listen_fd = -1; // 未创建 TCP 监听。
    int client_fd = -1; // 初始没有已接入的上位机。
    DroneCameraShmRing *shm_ring = NULL; // 成功 mmap 后才指向共享环。
    bool vpss_started = false; // 只有缩放组启动成功才进入相应清理分支。
    bool vi_bound = false; // 记录 VI 到 VPSS 的硬件连线是否建立。
    bool venc_started = false; // 记录 JPEG 通道是否需要停止和销毁。
    const VPSS_GRP vpss_grp = 0; // 单相机使用第 0 组硬件缩放。
    const VENC_CHN venc_chn = 0; // 单路 JPEG 预览使用第 0 编码通道。
    CVI_BOOL chn_enable[VPSS_MAX_PHY_CHN_NUM] = {0}; // 默认关掉所有输出，按消费者分别启用。
    VPSS_GRP_ATTR_S grp_attr = {0}; // 组属性描述三路共用的输入。
    VPSS_CHN_ATTR_S chn_attr[VPSS_MAX_PHY_CHN_NUM] = {0}; // 子通道各自配置输出尺寸、格式和方向。

    if (use_shm) { // 按配置建立供视觉进程共享的帧环。
        (void)mkdir("/dev/shm", 01777); // 尝试准备 POSIX 共享内存目录；已存在时可照常使用。
        shm_fd = shm_open(opt.shm_name, O_CREAT | O_RDWR, 0600); // 创建或打开同名对象，仅当前用户可读写。
        if (shm_fd < 0 || ftruncate(shm_fd, (off_t)sizeof(DroneCameraShmRing)) != 0) { // 对象必须能容纳完整的环和帧槽。
            fprintf(stderr, "drone-camera: cannot create shared memory %s: %s\n",
                    opt.shm_name, strerror(errno)); // 报告对象名及创建或调整大小失败的原因。
            exit_code = 5; // 标记运行资源初始化失败。
            goto cleanup; // 创建成功但调整失败时也要关闭描述符。
        }
        void *mapping = mmap(NULL, sizeof(DroneCameraShmRing), PROT_READ | PROT_WRITE, // 生产者需要可读写的整个帧环。
                             MAP_SHARED, shm_fd, 0); // 使用共享映射，让另一个进程能看到同一份帧数据。
        if (mapping == MAP_FAILED) { // 没有有效虚拟地址，不能初始化内存布局。
            fprintf(stderr, "drone-camera: cannot map shared memory %s: %s\n",
                    opt.shm_name, strerror(errno)); // 报告共享对象名和映射失败原因。
            exit_code = 5; // 标记共享内存初始化失败。
            goto cleanup; // 回收已打开的共享内存描述符。
        }
        shm_ring = mapping; // 后面的发布函数直接写同一份共享映射。
        const uint64_t session_id = (now_monotonic_us() << 12) ^ ((uint64_t)getpid() & 0xFFFULL); // 用时间和进程号帮助读者识别采集重启。
        drone_cam_shm_init_ring(shm_ring, session_id != 0 ? session_id : 1); // 初始化帧环，保留非零会话号。
    }
    if (opt.preview_listen > 0) { // 开启 TCP 预览时先确认端口可用。
        listen_fd = open_preview_listener(opt.preview_listen); // 创建非阻塞监听，尚不需要有客户端连入。
        if (listen_fd < 0) { // 例如端口已被占用。
            fprintf(stderr, "drone-camera: cannot listen on TCP port %u: %s\n",
                    opt.preview_listen, strerror(errno)); // 明确报出请求的端口和系统原因。
            exit_code = 5; // 标记预览资源初始化失败。
            goto cleanup; // 不启动硬件，先回收已经创建的共享资源。
        }
    }

    /* ===================== 配置三路硬件分流并启动采集 ===================== */

    grp_attr.stFrameRate.s32SrcFrameRate = -1; // 组入口沿用 VI 的送帧节拍，不在组级指定源帧率。
    grp_attr.stFrameRate.s32DstFrameRate = -1; // 不在组级做帧率转换，让各路输出配置决定。
    grp_attr.enPixelFormat = SAMPLE_PIXEL_FORMAT; // 组输入匹配 VI/ISP 输出的 NV21。
    grp_attr.u32MaxW = sns_size.u32Width; // 输入宽度上限覆盖感光芯片的整张图。
    grp_attr.u32MaxH = sns_size.u32Height; // 输入高度上限覆盖感光芯片的整张图。
    grp_attr.u8VpssDev = 0; // 使用第 0 个硬件缩放设备。

    // Chn 0 给视觉推理和 PPM 输出彩图；其他通道拷贝这套方向和缩放设置。
    chn_attr[VPSS_CHN0].u32Width = opt.width; // 主图宽度默认 640 px，由硬件缩放。
    chn_attr[VPSS_CHN0].u32Height = opt.height; // 主图高度默认 480 px，与预览分辨率无关。
    chn_attr[VPSS_CHN0].enVideoFormat = VIDEO_FORMAT_LINEAR; // 线性布局按行放像素，CPU 可按跨度取每一行。
    // 共享内存模式默认由硬件直接输出三平面 RGB888，省去下游 NPU 预处理解交错；仅 PPM 或显式指定时用交错格式。
    const bool prefer_planar_rgb = use_shm && !opt.packed_rgb;
    chn_attr[VPSS_CHN0].enPixelFormat = prefer_planar_rgb ? PIXEL_FORMAT_RGB_888_PLANAR : PIXEL_FORMAT_RGB_888;
    chn_attr[VPSS_CHN0].stFrameRate.s32SrcFrameRate = 30; // VPSS 按每秒 30 帧的名义输入节拍设置通道转换。
    chn_attr[VPSS_CHN0].stFrameRate.s32DstFrameRate = opt.target_fps; // 目标帧率为主采集配置，不在这里按预览限帧。
    chn_attr[VPSS_CHN0].u32Depth = 1; // 给应用取帧留一层队列，避免积下多张旧帧。
    chn_attr[VPSS_CHN0].bMirror = opt.mirror ? CVI_TRUE : CVI_FALSE; // 在硬件里左右镜像，不额外搬整张图。
    chn_attr[VPSS_CHN0].bFlip = opt.flip ? CVI_TRUE : CVI_FALSE; // 在硬件里上下翻转。
    if (opt.letterbox) { // 感光芯片与主图宽高比不同时，可保留物体原比例。
        chn_attr[VPSS_CHN0].stAspectRatio.enMode = ASPECT_RATIO_AUTO; // 硬件自动等比缩放到目标画框。
        chn_attr[VPSS_CHN0].stAspectRatio.bEnableBgColor = CVI_TRUE; // 用颜色填满图像周围剩下的像素。
        chn_attr[VPSS_CHN0].stAspectRatio.u32BgColor = 0x7C7C7CU; // 补边使用灰色，每个 RGB 分量为 0x7C。
    } else { // 拉伸模式用目标画框填满整张图。
        chn_attr[VPSS_CHN0].stAspectRatio.enMode = ASPECT_RATIO_NONE; // 不要求保留原宽高比，也不额外补边。
    }
    chn_enable[VPSS_CHN0] = need_rgb ? CVI_TRUE : CVI_FALSE; // 有彩图消费者才启用该通道。
    chn_attr[VPSS_CHN1] = chn_attr[VPSS_CHN0]; // 保持灰度和彩图的尺寸、补边、镜像及翻转一致。
    chn_attr[VPSS_CHN1].enPixelFormat = SAMPLE_PIXEL_FORMAT; // 改输出为 NV21，既可取首平面 Y，也能整帧送 JPEG。
    chn_enable[VPSS_CHN1] = need_gray_or_yuv_main ? CVI_TRUE : CVI_FALSE; // 共享内存或主尺寸预览需要该路时再启用。

    // Chn 2 单独生成预览小图，不用牺牲 Chn 0/1 的 640×480 输入来省网络带宽。
    chn_attr[VPSS_CHN2] = chn_attr[VPSS_CHN1]; // 沿用符合硬件 JPEG 输入要求的 NV21 和相机方向。
    chn_attr[VPSS_CHN2].u32Width = opt.preview_width; // 独立缩放的默认宽度为 320 px。
    chn_attr[VPSS_CHN2].u32Height = opt.preview_height; // 独立缩放的默认高度为 240 px。
    chn_enable[VPSS_CHN2] = preview_uses_chn2 ? CVI_TRUE : CVI_FALSE; // 预览尺寸和主图不同时才多开一路。

    CaptureStartResult start_result = start_capture_pipeline(&vi_cfg, vpss_grp, chn_enable, // 启动输入和选中的输出通道。
                                                             &grp_attr, chn_attr, opt.target_fps); // 同时按目标帧率配置 ISP。
    if (start_result == CAPTURE_START_VPSS_ERROR &&
        chn_attr[VPSS_CHN0].enPixelFormat == PIXEL_FORMAT_RGB_888_PLANAR) {
        fprintf(stderr, "drone-camera: VPSS_CHN0 planar RGB888 unavailable; falling back to packed RGB888\n");
        chn_attr[VPSS_CHN0].enPixelFormat = PIXEL_FORMAT_RGB_888;
        start_result = start_capture_pipeline(&vi_cfg, vpss_grp, chn_enable,
                                              &grp_attr, chn_attr, opt.target_fps);
    }
    if (start_result == CAPTURE_START_VPSS_ERROR && preview_uses_chn2) { // 三路启动失败时尝试取消预览专用支路。
        fprintf(stderr, "drone-camera: VPSS_CHN2 init/start failed; using VPSS_CHN1 at %ux%u for JPEG\n",
                opt.width, opt.height); // 提示预览会改为主图尺寸。
        preview_uses_chn2 = false; // 主循环不再尝试从 Chn 2 取 JPEG 输入。
        need_gray_or_yuv_main = true; // 即使没启用共享内存，也必须取 Chn 1 的帧给预览。
        chn_enable[VPSS_CHN2] = CVI_FALSE; // 重启时不分配第三路缩放通道和缓冲池。
        chn_enable[VPSS_CHN1] = CVI_TRUE; // 用主尺寸 NV21 供 JPEG 编码器。
        start_result = start_capture_pipeline(&vi_cfg, vpss_grp, chn_enable, // 前次资源已回收，按调整后的配置重新启动。
                                              &grp_attr, chn_attr, opt.target_fps); // 保留主图尺寸、格式和目标帧率。
    }
    if (start_result != CAPTURE_START_OK) { // 原配置或备用配置都不能启动时，不进入采集循环。
        if (start_result == CAPTURE_START_VPSS_ERROR) { // 系统和传感器错误已经在初始化函数内输出。
            fprintf(stderr, "drone-camera: VPSS init/start failed\n"); // 为最终的硬件分流失败补充日志。
        }
        exit_code = 5; // 报媒体资源初始化失败。
        goto cleanup; // 硬件失败路径已回收自己的部分，这里再回收网络和共享内存。
    }
    vpss_started = true; // 从此处起，退出时要停掉缩放组和视频输入。
    const uint32_t jpeg_width = preview_uses_chn2 ? opt.preview_width : opt.width; // 编码尺寸必须匹配实际使用的通道。
    const uint32_t jpeg_height = preview_uses_chn2 ? opt.preview_height : opt.height; // 备用路径使用主图高度。
    if (use_preview) { // 关闭预览时，不创建硬件编码通道。
        if (!init_jpeg_venc(venc_chn, jpeg_width, jpeg_height, opt.jpeg_quality)) { // 预备编码器，之后由循环按需送帧。
            fprintf(stderr, "drone-camera: hardware JPEG VENC init failed\n"); // 说明是 JPEG 通道创建或启动失败。
            exit_code = 5; // 标记编码资源初始化失败。
            goto cleanup; // 回收已启动的采集流水线。
        }
        venc_started = true; // 清理时需要停止接收并销毁该通道。
    }

    if (SAMPLE_COMM_VI_Bind_VPSS(0, 0, vpss_grp) != CVI_SUCCESS) { // 类似连好硬件触发：让 VI 0 的通道 0 直接给 VPSS 送图。
        fprintf(stderr, "drone-camera: SAMPLE_COMM_VI_Bind_VPSS failed\n"); // 区分模块各自启动但相互绑定失败。
        exit_code = 5; // 没连好输入，不能进入取帧阶段。
        goto cleanup; // 回收相机、缩放和编码资源。
    }
    vi_bound = true; // 后续清理先解绑，再销毁两端。

    /* ===================== 预热与持续取帧 ===================== */

    for (int warmup = 0; warmup < opt.warmup_frames && g_running; ++warmup) { // 让自动曝光和颜色增益先稳定，不发布这些帧。
        if (need_rgb) { // 有彩图时用它作为预热的主通道。
            drain_vpss_channel(vpss_grp, VPSS_CHN0, 1500); // 主通道最多等 1500 ms 出一张。
        }
        if (need_gray_or_yuv_main) { // NV21 通道也要及时把缓冲块还给硬件。
            drain_vpss_channel(vpss_grp, VPSS_CHN1, need_rgb ? 5 : 1500); // 已等过 RGB 时只给此路 5 ms；否则作主通道。
        }
        if (preview_uses_chn2) { // 清掉预览专用通道已排队的旧图。
            drain_vpss_channel(vpss_grp, VPSS_CHN2, (need_rgb || need_gray_or_yuv_main) ? 0 : 1500); // 只有它是唯一通道时才等待。
        }
    }

    char preview_summary[80] = "off"; // 未启用 JPEG 时在启动日志中明确标出。
    if (use_preview) { // 启用时展示可能经过回退的真实预览分辨率。
        snprintf(preview_summary, sizeof(preview_summary), "%ux%u@%uHz Q%u port=%u", // 汇总尺寸、帧率上限、质量因子和端口。
                 jpeg_width, jpeg_height, opt.preview_fps, opt.jpeg_quality, opt.preview_listen); // 使用编码器的实际尺寸和输出配置。
    }
    // 报告感光芯片输入、主图输出和已启用的出口，便于检查启动参数。
    fprintf(stderr, "drone-camera: ready (%ux%u -> %ux%u@%dHz, shm=%s, preview=%s, ppm=%s)\n",
            sns_size.u32Width, sns_size.u32Height, opt.width, opt.height, // 传感器画幅与缩放后的主图宽高。
            opt.target_fps, use_shm ? opt.shm_name : "off", preview_summary, // 主图目标帧率、共享对象名和预览配置。
            opt.write_ppm ? abs_output : "off"); // 仅在启用文件输出时报告绝对路径。

    const uint64_t preview_interval_us = 1000000ULL / (uint64_t)opt.preview_fps; // 预览编码尝试之间至少间隔的微秒数。
    uint64_t last_preview_send_us = 0; // 没试发过时不限制第一帧。
    uint64_t published_seq = 0; // 每轮处理后续会取新序号，第一次发布使用 1。
    uint64_t fps_window_start_us = now_monotonic_us(); // 用单调时钟统计采集循环实际帧率。
    uint32_t fps_window_frames = 0; // 统计窗口内处理的帧数，不是发送的 JPEG 数。
    uint32_t cam_fps_x10 = (uint32_t)(opt.target_fps * 10); // 首个统计窗口完成前暂用目标帧率 ×10。

    while (g_running) { // 继续采集，直到收到退出信号或出现不能继续的输入/输出故障。
        if (listen_fd >= 0) { // TCP 模式每轮顺手检查连接，不为等待连接暂停采集。
            poll_preview_client(listen_fd, &client_fd); // 接入新客户端并回收已断开的连接。
        }

        VIDEO_FRAME_INFO_S rgb_frame = {0}; // Chn 0 的彩图地址、尺寸和行跨度。
        VIDEO_FRAME_INFO_S yuv_frame = {0}; // Chn 1 的全尺寸 NV21，供灰度图或主尺寸 JPEG 使用。
        VIDEO_FRAME_INFO_S preview_frame = {0}; // Chn 2 独立缩放的小尺寸 NV21。
        if (need_rgb) { // 彩图是共享内存或 PPM 的主输入。
            const CVI_S32 ret = CVI_VPSS_GetChnFrame(vpss_grp, VPSS_CHN0, &rgb_frame, 1500); // 主通道等待新帧，超时 1500 ms。
            if (ret != CVI_SUCCESS) { // 主输入断流时无法正常发布彩图。
                if (g_running) { // 信号退出引起的取帧失败不记作相机故障。
                    fprintf(stderr, "drone-camera: VPSS_CHN0 timeout/error (%#x)\n", ret); // 保留 SDK 错误码便于定位故障。
                    exit_code = 6; // 让调用方知道是彩图采集异常退出。
                }
                break; // 没持有成功返回的彩图，直接进入清理。
            }
        }
        const bool have_yuv = need_gray_or_yuv_main && // 没开 Chn 1 就不取，也不触碰其缓冲。
            CVI_VPSS_GetChnFrame(vpss_grp, VPSS_CHN1, &yuv_frame, need_rgb ? 5 : 1500) == CVI_SUCCESS; // 有 RGB 时最多再等灰度 5 ms。
        const bool have_preview = preview_uses_chn2 && // 就算没有客户端也取走已入队的预览帧，之后归还以便硬件复用。
            CVI_VPSS_GetChnFrame(vpss_grp, VPSS_CHN2, &preview_frame, 0) == CVI_SUCCESS; // 小图没准备好就立即返回，不拉长主图等待。
        if (!need_rgb && !have_yuv && !have_preview && use_preview) { // 纯预览模式尚无可处理的帧。
            if (preview_uses_chn2) { // 独立预览通道的取帧是零等待，不能让循环空转。
                (void)poll(NULL, 0, 5); // 稍等 5 ms 再尝试取帧，不轮询任何描述符。
            }
            continue; // 没有图就不计帧、不编码。
        }

        const uint64_t stamp_us = now_monotonic_us(); // 用应用取帧后的本机时间，不是传感器的曝光时刻。
        ++published_seq; // 同轮的共享内存、PPM 和 JPEG 都使用这一序号。
        ++fps_window_frames; // 按循环处理次数统计，不因预览跳帧而减少。
        if (stamp_us > fps_window_start_us + 500000ULL) { // 超过半秒更新一次采集速率，避免单帧间隔抖动影响读数。
            const double dt_s = (double)(stamp_us - fps_window_start_us) * 1e-6; // 把窗口历时从微秒换成秒。
            cam_fps_x10 = (uint32_t)((double)fps_window_frames / dt_s * 10.0 + 0.5); // 帧数除以秒数，再四舍五入到 0.1 帧/s。
            fps_window_start_us = stamp_us; // 下一窗口从最新一轮的时间点起算。
            fps_window_frames = 0; // 清除已经用于上一个窗口的计数。
        }

        if (use_shm) { // 先交给视觉进程，再考虑本地文件和网络预览。
            publish_shm_frame(shm_ring, &rgb_frame.stVFrame, have_yuv ? &yuv_frame.stVFrame : NULL, // 灰度缺帧时仍可以发布彩图。
                              published_seq, stamp_us, opt.width, opt.height); // 共享环使用主图规格，和预览大小无关。
        }
        const bool wrote_ppm = !opt.write_ppm || // 未启用 PPM 时不访问文件，视为无错误。
            write_atomic_ppm(abs_output, &rgb_frame.stVFrame, stamp_us, published_seq); // 仍持有彩图缓冲，先把所需像素写完。
        if (need_rgb) { // 成功取到的每个 VPSS 帧都要归还。
            (void)CVI_VPSS_ReleaseChnFrame(vpss_grp, VPSS_CHN0, &rgb_frame); // JPEG 不用 RGB，送预览前就能把该块还回池中。
        }
        if (!wrote_ppm) { // 已启用的本地输出不能完整写出。
            fprintf(stderr, "drone-camera: failed to write atomic PPM to %s\n", abs_output); // 报出失败的成品路径。
            exit_code = 7; // 标记文件输出失败；先归还其他帧，再退出。
        }

        /* ===================== 按需编码预览与归还帧 ===================== */

        int out_fd = client_fd >= 0 ? client_fd : opt.jpeg_fd; // TCP 客户端优先；两种出口都没有时为负值。
        const VIDEO_FRAME_INFO_S *jpeg_frame = preview_uses_chn2 // 选择与编码器尺寸匹配的 NV21 支路。
            ? (have_preview ? &preview_frame : NULL) // 独立小图通道这一轮没有帧就跳过。
            : (have_yuv ? &yuv_frame : NULL); // 同尺寸或回退模式用 Chn 1，不临时拿 RGB 转换。
        bool output_alive = true; // 未尝试写预览或仅跳帧时，保留现有连接。
        if (wrote_ppm && out_fd >= 0 && jpeg_frame != NULL && // 无客户端且无外部 fd 时完全不调用 VENC 编码。
            (last_preview_send_us == 0 || stamp_us - last_preview_send_us >= preview_interval_us)) { // 仅在到达预览节拍时尝试。
            struct pollfd pfd = {.fd = out_fd, .events = POLLOUT}; // 先问内核有无发送空间，避免压完图才发现堵了。
            if (poll(&pfd, 1, 0) > 0) { // 忙时不等空间，不编码这帧；主图已经发布。
                if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) { // 连接异常比可写状态优先处理。
                    output_alive = false; // 本轮收回帧后再关闭故障输出。
                } else if (pfd.revents & POLLOUT) { // 有空间才让硬件压缩并发送。
                    last_preview_send_us = stamp_us; // 记录本次尝试，哪怕编码失败也遵守限帧。
                    output_alive = encode_and_stream_jpeg(venc_chn, jpeg_frame, out_fd, // 把硬件 JPEG 和 20 字节 DJPG 头发出去。
                                                          published_seq, cam_fps_x10); // 上位机可据此显示帧号与采集帧率。
                }
            }
        }
        if (have_preview) { // 编码、跳帧和拥塞都必须归还小图通道的 VB 块。
            (void)CVI_VPSS_ReleaseChnFrame(vpss_grp, VPSS_CHN2, &preview_frame); // 让缩放器继续生成新小图。
        }
        if (have_yuv) { // 保持 Chn 1 到预览尝试结束，避免编码器还在读时被回收。
            (void)CVI_VPSS_ReleaseChnFrame(vpss_grp, VPSS_CHN1, &yuv_frame); // 释放主 NV21 缓冲，不影响已拷入共享内存的 Y。
        }
        if (!wrote_ppm) { // 所有已取出的帧都归还后才处理文件错误。
            break; // 退出采集，保留上面设置的文件失败退出码。
        }
        if (!output_alive) { // 短写超时或套接字故障时，不能把下一张 JPEG 接在一个残帧后面。
            if (client_fd >= 0) { // 出错的是当前 TCP 连接。
                close_preview_client(&client_fd); // 保留监听和相机，让上位机能重连。
            } else { // 没有 TCP 客户端，出错的是外部传入的描述符。
                close(opt.jpeg_fd); // 关闭失效的输出，避免在后续帧重复报错。
                opt.jpeg_fd = -1; // 清掉旧句柄，之后没有 TCP 客户端就不编码。
                if (!use_shm) { // 外部输出停掉后，没有共享内存消费者需要继续采集。
                    break; // 结束此次采集进程。
                }
            }
        }

        if (opt.once) { // 单帧模式处理完一帧就退出。
            // 输出脚本可直接读取的 JSON，包含帧序号、时间、主图尺寸和输出路径。
            printf("{\"type\":\"camera_frame\",\"sequence\":%" PRIu64 ",\"time_us\":%" PRIu64
                   ",\"width\":%u,\"height\":%u,\"path\":\"%s\"}\n",
                   published_seq, stamp_us, opt.width, opt.height, abs_output); // 时间是单调时钟微秒，宽高是像素数。
            fflush(stdout); // 立即把结果交给调用方。
            break; // 不再获取第二帧。
        }
        if (!need_rgb && !use_preview) { // 没有需要等待的图片出口时，主动减少空转。
            (void)poll(NULL, 0, 1000 / opt.target_fps); // 按采集节拍休眠，poll 的单位为 ms。
        }
    }

    /* ===================== 退出与失败回收 ===================== */

cleanup: // 正常退出和启动中途失败都只清理已经获取的资源。
    if (client_fd >= 0) { // 先终止活跃的网络输出。
        close_preview_client(&client_fd); // 让上位机读到连接关闭。
    }
    if (listen_fd >= 0) { // 只有启用 TCP 监听才能持有此 fd。
        close(listen_fd); // 释放端口，不再接入客户端。
    }
    if (shm_ring != NULL) { // 已实际映射到进程才解除映射。
        munmap(shm_ring, sizeof(DroneCameraShmRing)); // 解除本进程的映射，不删除同名共享内存对象。
    }
    if (shm_fd >= 0) { // 映射前失败也可能已创建共享对象。
        close(shm_fd); // 关闭本进程持有的对象描述符。
    }
    if (vi_bound) { // 绑定成功才有硬件连线要拆。
        SAMPLE_COMM_VI_UnBind_VPSS(0, 0, vpss_grp); // 停止 VI 向 VPSS 送新帧。
    }
    if (venc_started) { // JPEG 通道已开始接收才走完整停止流程。
        CVI_VENC_StopRecvFrame(venc_chn); // 关掉编码器接收入口。
        CVI_VENC_ResetChn(venc_chn); // 清掉编码通道还保留的状态。
        CVI_VENC_DestroyChn(venc_chn); // 销毁硬件通道，释放码流缓冲。
    }
    if (vpss_started) { // 只有整条采集链路成功启动才需要在此处停掉。
        stop_vpss_pipeline(vpss_grp, chn_enable); // 停止硬件分流并销毁输出通道。
        release_all_vb_mmaps(); // 公共池释放前，先解除 CPU 到物理块的所有映射。
        stop_capture_pipeline(&vi_cfg); // 停 ISP 和 VI，最后释放媒体系统与 VB 池。
    }
    close(lock_fd); // 硬件资源都已归还，再允许另一个进程占用相机。
    return exit_code; // 把正常退出或相应故障状态交给调用方。
}
