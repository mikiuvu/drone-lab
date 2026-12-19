/**
 * @file camera_shm.h
 * @brief drone-camera 与 drone-onboard 共用的图像缓冲和读写约定。
 * @note 两个进程把 /dev/shm 中的同一块内存当作“公共黑板”，好比 STM32 的 DMA
 *       双缓冲，不过这里有 4 个图像槽轮流写。相机写之前挂奇数牌，写完再挂偶数牌；
 *       主控复制前后都看一遍牌子，发现相机中途覆盖了该槽就丢掉这次结果，避免花屏。
 *       这种前后对号、不用互斥锁等写端的做法叫 Seqlock。
 *       相机重新启动时换一个 session_id，主控就不会用上一次启动的帧号挡住新帧。
 */
#ifndef DRONE_CAMERA_SHM_H // C 和 C++ 都可包含此头，避免同一文件内重复展开。
#define DRONE_CAMERA_SHM_H // 记录本头文件已展开。

#include <stdbool.h> // 让 C 端也能用 bool 表示读写条件。
#include <stddef.h>  // 提供容量和长度使用的 size_t，以及空指针 NULL。
#include <stdint.h>  // 共享结构使用固定宽度整数，读写两端按相同的字节布局访问。
#include <string.h>  // 比较名称、清零控制字段、复制像素都用这里的函数。

/* ===================== 共享内存的尺寸和格式 ===================== */

#define DRONE_CAM_SHM_MAGIC          0x4443534DU // 固定识别码，用来区分相机缓冲和其他共享内存。
#define DRONE_CAM_SHM_VERSION        1U         // 两个进程必须按同一版结构布局读写。
#define DRONE_CAM_SHM_SLOTS          4U         // 像轮流使用四块画板，读者没追上时可跳到最新一块。
#define DRONE_CAM_SHM_MAX_WIDTH      640U       // 每槽最多 640 列像素。
#define DRONE_CAM_SHM_MAX_HEIGHT     480U       // 每槽最多 480 行像素。
#define DRONE_CAM_SHM_RGB_BYTES      (DRONE_CAM_SHM_MAX_WIDTH * DRONE_CAM_SHM_MAX_HEIGHT * 3U) // RGB888 每像素 3 字节，共 921,600 字节（900 KiB）。
#define DRONE_CAM_SHM_GRAY_BYTES     (DRONE_CAM_SHM_MAX_WIDTH * DRONE_CAM_SHM_MAX_HEIGHT) // 灰度每像素 1 字节，共 307,200 字节（300 KiB）。
#define DRONE_CAM_SHM_DEFAULT_NAME   "/drone_camera_ring" // 默认对象在 Linux 下对应 /dev/shm/drone_camera_ring。
#define DRONE_CAM_SHM_URI_PREFIX     "shm://"   // 配置路径带这个前缀时，按共享内存名称处理。
#define DRONE_CAM_SLOT_FLAG_HAS_RGB  (1U << 0)  // 第 0 位置 1：本槽有完整的 RGB888 彩图。
#define DRONE_CAM_SLOT_FLAG_HAS_GRAY (1U << 1)  // 第 1 位置 1：本槽有完整的单通道灰度图。
#define DRONE_CAM_SLOT_FLAG_HAS_RGB_PLANAR (1U << 2) // 第 2 位置 1：slot->rgb 为连续三平面 RRR...GGG...BBB...；清零表示交错 RGBRGB...。

#ifdef __cplusplus // 两种语言的对齐写法不同，实际布局必须一致。
#define DRONE_CAM_SHM_ALIGN8 alignas(8) // C++：让 64 位原子字段落在 8 字节边界上。
#else // C 端由相机进程使用。
#define DRONE_CAM_SHM_ALIGN8 _Alignas(8) // C11：同样要求 8 字节对齐。
#endif // __cplusplus

/** @brief 一个图像槽，前面是帧说明和读写标记，后面是紧密排列的像素。 */
typedef struct DroneCameraShmSlot {
    DRONE_CAM_SHM_ALIGN8 uint64_t seq_begin; ///< 8 字节；0 表示空槽，奇数表示正在写，非零偶数表示写完。
    uint64_t seq_end;                       ///< 8 字节；提交时先写它，再让 seq_begin 与它一致。
    uint64_t timestamp_us;                  ///< 8 字节；帧的本机单调时间，单位 us，不受系统校时影响。
    uint64_t frame_seq;                     ///< 8 字节；同一次相机启动内的帧号，从 1 开始。
    uint32_t width;                         ///< 4 字节；图像宽度，单位像素。
    uint32_t height;                        ///< 4 字节；图像高度，单位像素。
    uint32_t flags;                         ///< 4 字节；哪一路像素有效以对应的标志位为准。
    uint32_t reserved;                      ///< 4 字节；保留，初始化为 0。
    uint8_t rgb[DRONE_CAM_SHM_RGB_BYTES];    ///< 容量 900 KiB；每点按红、绿、蓝各 1 字节排列。
    uint8_t gray[DRONE_CAM_SHM_GRAY_BYTES];  ///< 容量 300 KiB；每点 1 字节亮度，来自 NV21 的 Y 平面。
} DroneCameraShmSlot; // 单槽是读者复制和检查覆盖的基本单位。

/** @brief 整块共享内存，开头写协议和最新帧位置，后面接四个槽。 */
typedef struct DroneCameraShmRing {
    uint32_t magic;                          ///< 4 字节；固定识别码，0 表示尚未发布。
    uint32_t version;                        ///< 4 字节；共享结构的协议版本。
    uint32_t num_slots;                      ///< 4 字节；当前协议规定为 4。
    uint32_t max_width;                      ///< 4 字节；每槽允许的最大宽度，单位像素。
    uint32_t max_height;                     ///< 4 字节；每槽允许的最大高度，单位像素。
    uint32_t header_pad;                     ///< 4 字节；补齐，让后面的会话号落在 8 字节边界上。
    DRONE_CAM_SHM_ALIGN8 uint64_t session_id; ///< 8 字节；每次启动更换，0 表示正在初始化。
    uint64_t latest_seq;                     ///< 8 字节；最新已提交帧号，0 表示还没有有效帧。
    uint32_t latest_slot;                    ///< 4 字节；最新帧所在槽号，范围 0 到 3。
    uint32_t reserved[5];                    ///< 20 字节；保留，初始化为 0。
    DroneCameraShmSlot slots[DRONE_CAM_SHM_SLOTS]; ///< 4 个图像槽，写满一圈后从第 0 槽继续。
} DroneCameraShmRing; // 创建和映射共享内存时都以这整个结构的大小为准。

#undef DRONE_CAM_SHM_ALIGN8 // 对齐写法只在上面两个共享结构内使用。

/** @brief 像素复制成功后随帧返回的说明，不指向会被相机覆盖的槽。 */
typedef struct DroneCameraShmReadMeta {
    uint64_t session_id;  ///< 8 字节；本帧所属的相机启动会话。
    uint64_t frame_seq;   ///< 8 字节；本帧在该会话内的序号。
    uint64_t timestamp_us; ///< 8 字节；本机单调时间，单位 us。
    uint32_t width;       ///< 4 字节；实际宽度，单位像素。
    uint32_t height;      ///< 4 字节；实际高度，单位像素。
    uint32_t flags;       ///< 4 字节；槽内哪一路数据有效，不代表读者一定复制了它。
} DroneCameraShmReadMeta; // 由读者自己的内存保存。

/** @brief 零拷贝直读共享槽的定位凭证，用于预处理前后核对 Seqlock 未被覆盖。 */
typedef struct DroneCameraShmSlotRef {
    uint64_t session_id;   ///< 8 字节；所属相机会话号。
    uint64_t frame_seq;    ///< 8 字节；本槽帧号。
    uint64_t timestamp_us; ///< 8 字节；采集单调时间，单位 us。
    uint64_t seq_gen;      ///< 8 字节；偶数提交代数，供读写前后一致校验。
    uint32_t slot_idx;     ///< 4 字节；槽下标，范围 0..3。
    uint32_t width;        ///< 4 字节；图像宽度，单位像素。
    uint32_t height;       ///< 4 字节；图像高度，单位像素。
    uint32_t flags;        ///< 4 字节；像素有效位与平面布局标志。
} DroneCameraShmSlotRef;

/* ===================== 共享内存名称 ===================== */

/**
 * @brief 把配置中的共享内存名称整理成 shm_open 接受的 /名称。
 * @param raw 输入名称，可带 shm:// 前缀或开头的斜杠。
 * @param out_buf 输出缓冲，可与输入重叠。
 * @param out_cap 输出容量，单位字节，包含开头的 / 和结尾的 NUL。
 * @return 名称合法且放得下时为 true。
 */
static inline bool drone_cam_shm_normalize_name(const char *raw, char *out_buf, size_t out_cap) {
    if (raw == NULL || out_buf == NULL || out_cap < 3U) { // 最短名称也要存下 /、一个字符和 NUL。
        return false; // 指针或容量不够，不能写输出。
    }
    const size_t prefix_len = sizeof(DRONE_CAM_SHM_URI_PREFIX) - 1U; // 前缀长度不算结尾 NUL。
    if (strncmp(raw, DRONE_CAM_SHM_URI_PREFIX, prefix_len) == 0) { // 先认出配置里的 shm://。
        raw += prefix_len; // shm_open 不需要这段前缀。
    }
    if (*raw == '/') { // 名称可能已经自带开头的斜杠。
        ++raw; // 先略过它，输出时统一补一个。
    }
    const size_t name_len = strlen(raw); // 这里只数实际名称的字节。
    if (name_len == 0U || name_len > 255U || name_len > out_cap - 2U || // Linux 单个名字最多 255 字节，也不能超过输出容量。
        strchr(raw, '/') != NULL || strcmp(raw, ".") == 0 || strcmp(raw, "..") == 0) { // 这里接收对象名，不接收多级目录或 .、..。
        return false; // 保持输出不变。
    }
    memmove(out_buf + 1, raw, name_len + 1U); // 一起搬结尾 NUL；输入输出即使重叠也能原地整理。
    out_buf[0] = '/'; // 补上 shm_open 要求的开头斜杠。
    return true; // 输出现在可以直接交给 shm_open。
}

/* ===================== 相机写帧 ===================== */

/**
 * @brief 把旧帧标为无效，保留像素区，发布新的相机会话。
 * @param ring 写端映射的共享缓冲。
 * @param session_id 本次启动的会话号；传 0 时改用 1。
 */
static inline void drone_cam_shm_init_ring(DroneCameraShmRing *ring, uint64_t session_id) {
    __atomic_store_n(&ring->session_id, 0U, __ATOMIC_RELEASE); // 先亮出“正在初始化”，让读者停止取旧帧。
    __atomic_thread_fence(__ATOMIC_ACQ_REL); // RISC-V 等 CPU 可能调整访存先后，这里把挂牌卡在清槽之前。
    __atomic_store_n(&ring->latest_seq, 0U, __ATOMIC_RELAXED); // 还没有新会话的已提交帧。
    __atomic_store_n(&ring->latest_slot, 0U, __ATOMIC_RELAXED); // 恢复默认槽号，有帧前不据此取图。
    ring->header_pad = 0U; // 初始化填充字段。
    memset(ring->reserved, 0, sizeof(ring->reserved)); // 保留字段统一置零。
    for (uint32_t slot_idx = 0; slot_idx < DRONE_CAM_SHM_SLOTS; ++slot_idx) { // 四个槽都要标空，不需要清理大块像素。
        DroneCameraShmSlot *slot = &ring->slots[slot_idx]; // 只处理当前槽的帧头。
        __atomic_store_n(&slot->seq_begin, 0U, __ATOMIC_RELAXED); // 读端看到 0 就不会接受这个槽。
        __atomic_store_n(&slot->seq_end, 0U, __ATOMIC_RELAXED); // 槽还没有任何提交。
        slot->timestamp_us = 0U; // 不沿用上一张图的时间。
        slot->frame_seq = 0U; // 真实帧从 1 开始编号。
        slot->width = 0U; // 空槽没有有效列。
        slot->height = 0U; // 空槽没有有效行。
        slot->flags = 0U; // 保留在内存里的旧像素都不再有效。
        slot->reserved = 0U; // 保留字段回到默认值。
    }
    __atomic_store_n(&ring->version, DRONE_CAM_SHM_VERSION, __ATOMIC_RELAXED); // 写版本，随识别码一起发布。
    __atomic_store_n(&ring->num_slots, DRONE_CAM_SHM_SLOTS, __ATOMIC_RELAXED); // 告诉读端共享区按四槽布局。
    ring->max_width = DRONE_CAM_SHM_MAX_WIDTH; // 记录每槽容纳的最大列数。
    ring->max_height = DRONE_CAM_SHM_MAX_HEIGHT; // 记录每槽容纳的最大行数。
    __atomic_store_n(&ring->magic, DRONE_CAM_SHM_MAGIC, __ATOMIC_RELEASE); // 先让前面填好的协议头对读者可见。
    __atomic_store_n(&ring->session_id, session_id == 0U ? 1U : session_id, __ATOMIC_RELEASE); // 最后亮出新会话号，0 留给初始化。
}

/**
 * @brief 选中本帧要写的槽，先挂“正在写”的牌子。
 * @param ring 写端映射的共享缓冲，只由相机进程写。
 * @param frame_seq 本次会话内的帧号，从 1 开始。
 * @param out_slot_idx 返回所选槽的下标，提交时原样传回。
 * @return 可写入本帧像素的槽。
 */
static inline DroneCameraShmSlot *drone_cam_shm_write_begin(DroneCameraShmRing *ring,
                                                           uint64_t frame_seq,
                                                           uint32_t *out_slot_idx) {
    const uint32_t slot_idx = (uint32_t)((frame_seq - 1ULL) % DRONE_CAM_SHM_SLOTS); // 第一帧进 0 号槽，之后按 0、1、2、3 循环。
    DroneCameraShmSlot *slot = &ring->slots[slot_idx]; // 拿到这一帧要改写的画板。
    const uint64_t odd_gen = (frame_seq << 1) | 1ULL; // 帧号左移一位空出最低位，置 1 就变成“正在写”的奇数。
    __atomic_store_n(&slot->seq_begin, odd_gen, __ATOMIC_RELEASE); // 原子换牌，主控看到奇数就暂不复制。
    __atomic_thread_fence(__ATOMIC_ACQ_REL); // 防止 RISC-V 等 CPU 把下面的像素写入提前到挂牌之前。
    *out_slot_idx = slot_idx; // 写完后还要凭同一个槽号提交。
    return slot; // 写端从这里开始放入像素。
}

/**
 * @brief 像素填完后补上帧说明，再把这个槽公布为最新帧。
 * @param ring 写端映射的共享缓冲。
 * @param slot_idx 开始写入时得到的槽号。
 * @param frame_seq 与开始写入时相同的帧号。
 * @param timestamp_us 帧的本机单调时间，单位 us。
 * @param width 图像宽度，单位像素。
 * @param height 图像高度，单位像素。
 * @param flags 本槽有效的像素格式，由 DRONE_CAM_SLOT_FLAG_HAS_* 组合。
 */
static inline void drone_cam_shm_write_commit(DroneCameraShmRing *ring, uint32_t slot_idx,
                                               uint64_t frame_seq, uint64_t timestamp_us,
                                               uint32_t width, uint32_t height, uint32_t flags) {
    DroneCameraShmSlot *slot = &ring->slots[slot_idx]; // 找回已经填完像素的槽。
    slot->timestamp_us = timestamp_us; // 把相机的取帧时间和这张图一起交给主控。
    slot->frame_seq = frame_seq; // 保留帧号，读端可判断是否重复。
    slot->width = width; // 告诉读端一行有多少个像素。
    slot->height = height; // 告诉读端一共要读多少行。
    slot->flags = flags; // 没填好的图像格式不要置位。
    const uint64_t even_gen = frame_seq << 1; // 最低位留 0，同一帧的“写完了”标记就是这个偶数。
    __atomic_store_n(&slot->seq_end, even_gen, __ATOMIC_RELEASE); // 先写结束牌，前面的像素和说明随它发布。
    __atomic_store_n(&slot->seq_begin, even_gen, __ATOMIC_RELEASE); // 再摘掉奇数牌；两个标记相同，读者才会复制。
    __atomic_store_n(&ring->latest_slot, slot_idx, __ATOMIC_RELEASE); // 槽已完整，更新读端要去的位置。
    __atomic_store_n(&ring->latest_seq, frame_seq, __ATOMIC_RELEASE); // 最后公布新帧号，让读端知道有新图。
}

/* ===================== 主控读帧 ===================== */

/**
 * @brief 尝试复制最新帧，发现槽被覆盖时重试，不持锁等相机写完。
 * @param ring 读端映射的共享缓冲。
 * @param last_session_id 上次接受的会话号，首次读取可传 0。
 * @param last_frame_seq 上次接受的帧号；会话号变了就不再与它比较。
 * @param dst_rgb RGB888 输出地址，传 NULL 跳过彩图。
 * @param dst_rgb_cap RGB888 输出容量，单位字节。
 * @param dst_gray 灰度输出地址，传 NULL 跳过灰度图。
 * @param dst_gray_cap 灰度输出容量，单位字节。
 * @param out_meta 复制成功后的帧信息。
 * @return 1 表示成功，0 表示无新帧或写入冲突，-1 表示协议或缓冲参数无效。
 * @note 复制前后都检查标记；若相机写到了正在复制的槽，哪怕已复制一半也不交给上层。
 *       返回 1 后，才可使用 out_meta 和已请求且确实有效的像素。
 */
static inline int drone_cam_shm_try_read_latest(const DroneCameraShmRing *ring,
                                               uint64_t last_session_id, uint64_t last_frame_seq,
                                               uint8_t *dst_rgb, size_t dst_rgb_cap,
                                               uint8_t *dst_gray, size_t dst_gray_cap,
                                               DroneCameraShmReadMeta *out_meta) {
    if (ring == NULL || out_meta == NULL) { // 尝试读帧至少要有共享区和帧信息的输出地址。
        return -1; // 必需参数不全。
    }
    const uint32_t magic = __atomic_load_n(&ring->magic, __ATOMIC_ACQUIRE); // 读到识别码后，再检查相机此前写好的协议头。
    if (magic == 0U) { // 共享区刚建好，相机还没公布协议头。
        return 0; // 下次轮询再看，不当作坏文件。
    }
    if (magic != DRONE_CAM_SHM_MAGIC || // 先确认这确实是相机的共享缓冲。
        __atomic_load_n(&ring->version, __ATOMIC_RELAXED) != DRONE_CAM_SHM_VERSION || // 版本不同，字段可能不在同一个位置。
        __atomic_load_n(&ring->num_slots, __ATOMIC_RELAXED) != DRONE_CAM_SHM_SLOTS) { // 槽数也要和本端的布局吻合。
        return -1; // 不按未知的布局读像素。
    }
    for (unsigned int attempt = 0; attempt < 2U; ++attempt) { // 首次没读稳最多再试一次，不在取帧线程里一直等。
        const uint64_t session_before = __atomic_load_n(&ring->session_id, __ATOMIC_ACQUIRE); // 记下复制前是哪次相机启动。
        if (session_before == 0U) { // 相机正在重置控制字段。
            return 0; // 本次不碰正在初始化的槽。
        }
        const uint64_t latest_seq = __atomic_load_n(&ring->latest_seq, __ATOMIC_ACQUIRE); // 先看相机是否公布了更新的帧号。
        if (latest_seq == 0U || (session_before == last_session_id && latest_seq <= last_frame_seq)) { // 同一次启动才比较旧帧号。
            return 0; // 未提交新帧，不搬像素。
        }
        const uint32_t slot_idx = __atomic_load_n(&ring->latest_slot, __ATOMIC_ACQUIRE); // 找到相机公布的最新槽。
        if (slot_idx >= DRONE_CAM_SHM_SLOTS) { // 防止坏槽号让读者访问共享区之外。
            return -1; // 四槽的下标只能是 0 到 3。
        }
        const DroneCameraShmSlot *slot = &ring->slots[slot_idx]; // 主控只读这块公共画板。
        const uint64_t begin_before = __atomic_load_n(&slot->seq_begin, __ATOMIC_ACQUIRE); // 先看开头牌，并记下数字供复制后比对。
        const uint64_t end_before = __atomic_load_n(&slot->seq_end, __ATOMIC_ACQUIRE); // 再看写者的结束牌是否对应同一帧。
        if ((begin_before & 1ULL) != 0U || begin_before == 0U || begin_before != end_before) { // 正在写、从未提交、两块牌不一致，都不能开始复制。
            continue; // 重看最新槽，不等这个槽写完。
        }

        const uint32_t width = slot->width; // 先把复制需要的列数读到本地。
        const uint32_t height = slot->height; // 行数也在这次检查的范围内。
        const uint32_t flags = slot->flags; // 看槽里实际有哪些像素。
        const uint64_t timestamp_us = slot->timestamp_us; // 帧时间随像素一起核对。
        const uint64_t frame_seq = slot->frame_seq; // 槽可能比先前看到的最新帧号更新，以槽内读稳的为准。
        const bool valid_size = width > 0U && width <= DRONE_CAM_SHM_MAX_WIDTH && // 列数不能为 0 或超出槽容量。
                                height > 0U && height <= DRONE_CAM_SHM_MAX_HEIGHT; // 行数也按相同规则检查。
        const size_t gray_bytes = valid_size ? (size_t)width * height : 0U; // 灰度每个点占 1 字节，字节数等于像素数。
        const size_t rgb_bytes = gray_bytes * 3U; // 彩图每个点有红、绿、蓝 3 字节。
        const bool copy_rgb = (flags & DRONE_CAM_SLOT_FLAG_HAS_RGB) != 0U && dst_rgb != NULL; // 有彩图且上层需要才搬。
        const bool copy_gray = (flags & DRONE_CAM_SLOT_FLAG_HAS_GRAY) != 0U && dst_gray != NULL; // 有灰度且上层需要才搬。
        const bool valid_caps = (!copy_rgb || dst_rgb_cap >= rgb_bytes) && // 不搬彩图就不用检查彩图缓冲容量。
                                (!copy_gray || dst_gray_cap >= gray_bytes); // 要搬灰度时才检查灰度缓冲是否放得下。
        if (valid_size && valid_caps) { // 先保住读写界限，哪怕这些字段随后被发现读到了半帧。
            if (copy_rgb) { // 只跑 AprilTag 时可省掉这块 900 KiB 的拷贝。
                memcpy(dst_rgb, slot->rgb, rgb_bytes); // 搬运当前宽高对应的彩图，不拷槽内剩余空间。
            }
            if (copy_gray) { // 只跑装甲板时可省掉这块 300 KiB 的拷贝。
                memcpy(dst_gray, slot->gray, gray_bytes); // 搬相机直接给出的亮度值，不在 CPU 上做彩图转灰度。
            }
        }

        __atomic_thread_fence(__ATOMIC_ACQUIRE); // 防止 RISC-V 等 CPU 提前复查标记，必须把复制过程整个夹在两次检查之间。
        const uint64_t begin_after = __atomic_load_n(&slot->seq_begin, __ATOMIC_ACQUIRE); // 复查看相机是否开始覆盖这块画板。
        const uint64_t end_after = __atomic_load_n(&slot->seq_end, __ATOMIC_ACQUIRE); // 也要识别相机已经写完另一张的情况。
        const uint64_t session_after = __atomic_load_n(&ring->session_id, __ATOMIC_ACQUIRE); // 检查复制期间相机有没有重启。
        if (begin_after != begin_before || end_after != begin_before || session_after != session_before) { // 任一标记变化，都不能相信刚才读到的内容。
            continue; // 不把可能“上半张新图、下半张旧图”的结果交出去。
        }
        if (!valid_size || !valid_caps) { // 现在确认了生产端没有同时改写，再把尺寸或容量问题算作错误。
            return -1; // 读到的帧放不进约定的缓冲。
        }
        if (frame_seq == 0U || (session_before == last_session_id && frame_seq <= last_frame_seq)) { // 最后对真实槽内帧号查重；新会话允许从 1 重新数。
            continue; // 槽内不是更新的有效帧，回到开头再看一次。
        }
        out_meta->session_id = session_before; // 上层拿它识别相机是否换了一次启动。
        out_meta->frame_seq = frame_seq; // 下次读取以这张已交付的帧为基准。
        out_meta->timestamp_us = timestamp_us; // 把核对过的帧时间交出去。
        out_meta->width = width; // 上层据此解释每一行。
        out_meta->height = height; // 上层据此解释总行数。
        out_meta->flags = flags; // 上层据此知道哪一路像素存在。
        return 1; // 复制期间槽和会话都没变化，可以用这张图。
    }
    return 0; // 本次没取到完整新帧，交给下一次轮询。
}

/**
 * @brief 不复制像素，仅原子查看最新彩图槽的元数据和 Seqlock 凭证。
 * @return 1 表示有更新的彩图槽可读，0 表示暂无新彩图或遇写入切换，-1 表示协议无效。
 */
static inline int drone_cam_shm_peek_latest_rgb(const DroneCameraShmRing *ring,
                                                uint64_t last_session_id, uint64_t last_frame_seq,
                                                DroneCameraShmSlotRef *out_ref) {
    if (ring == NULL || out_ref == NULL) {
        return -1;
    }
    const uint32_t magic = __atomic_load_n(&ring->magic, __ATOMIC_ACQUIRE);
    if (magic == 0U) {
        return 0;
    }
    if (magic != DRONE_CAM_SHM_MAGIC ||
        __atomic_load_n(&ring->version, __ATOMIC_RELAXED) != DRONE_CAM_SHM_VERSION ||
        __atomic_load_n(&ring->num_slots, __ATOMIC_RELAXED) != DRONE_CAM_SHM_SLOTS) {
        return -1;
    }
    for (unsigned int attempt = 0; attempt < 2U; ++attempt) {
        const uint64_t session_before = __atomic_load_n(&ring->session_id, __ATOMIC_ACQUIRE);
        if (session_before == 0U) {
            return 0;
        }
        const uint64_t latest_seq = __atomic_load_n(&ring->latest_seq, __ATOMIC_ACQUIRE);
        if (latest_seq == 0U || (session_before == last_session_id && latest_seq <= last_frame_seq)) {
            return 0;
        }
        const uint32_t slot_idx = __atomic_load_n(&ring->latest_slot, __ATOMIC_ACQUIRE);
        if (slot_idx >= DRONE_CAM_SHM_SLOTS) {
            return -1;
        }
        const DroneCameraShmSlot *slot = &ring->slots[slot_idx];
        const uint64_t begin_before = __atomic_load_n(&slot->seq_begin, __ATOMIC_ACQUIRE);
        const uint64_t end_before = __atomic_load_n(&slot->seq_end, __ATOMIC_ACQUIRE);
        if ((begin_before & 1ULL) != 0U || begin_before == 0U || begin_before != end_before) {
            continue;
        }
        const uint32_t width = slot->width;
        const uint32_t height = slot->height;
        const uint32_t flags = slot->flags;
        const uint64_t timestamp_us = slot->timestamp_us;
        const uint64_t frame_seq = slot->frame_seq;
        __atomic_thread_fence(__ATOMIC_ACQ_REL);
        const uint64_t begin_after = __atomic_load_n(&slot->seq_begin, __ATOMIC_ACQUIRE);
        const uint64_t end_after = __atomic_load_n(&slot->seq_end, __ATOMIC_ACQUIRE);
        const uint64_t session_after = __atomic_load_n(&ring->session_id, __ATOMIC_ACQUIRE);
        if (begin_after != begin_before || end_after != begin_before ||
            session_after != session_before) {
            continue;
        }
        if (width == 0U || width > DRONE_CAM_SHM_MAX_WIDTH ||
            height == 0U || height > DRONE_CAM_SHM_MAX_HEIGHT) {
            return -1;
        }
        if ((flags & DRONE_CAM_SLOT_FLAG_HAS_RGB) == 0U) {
            return 0;
        }
        if (frame_seq == 0U || (session_before == last_session_id && frame_seq <= last_frame_seq)) {
            continue;
        }
        out_ref->session_id = session_before;
        out_ref->frame_seq = frame_seq;
        out_ref->timestamp_us = timestamp_us;
        out_ref->seq_gen = begin_before;
        out_ref->slot_idx = slot_idx;
        out_ref->width = width;
        out_ref->height = height;
        out_ref->flags = flags;
        return 1;
    }
    return 0;
}

/**
 * @brief 核对共享槽在直读预处理前后仍保持同一会话与提交代数，未发生写覆盖。
 */
static inline bool drone_cam_shm_slot_still_valid(const DroneCameraShmRing *ring,
                                                  const DroneCameraShmSlotRef *ref) {
    if (ring == NULL || ref == NULL || ref->slot_idx >= DRONE_CAM_SHM_SLOTS) {
        return false;
    }
    __atomic_thread_fence(__ATOMIC_ACQ_REL);
    const DroneCameraShmSlot *slot = &ring->slots[ref->slot_idx];
    const uint64_t session = __atomic_load_n(&ring->session_id, __ATOMIC_ACQUIRE);
    const uint64_t begin = __atomic_load_n(&slot->seq_begin, __ATOMIC_ACQUIRE);
    const uint64_t end = __atomic_load_n(&slot->seq_end, __ATOMIC_ACQUIRE);
    return session == ref->session_id && begin == ref->seq_gen && end == ref->seq_gen;
}

#endif // DRONE_CAMERA_SHM_H
