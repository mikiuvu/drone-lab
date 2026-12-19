/**
 * @file terrain.cpp
 * @brief 三角网格校验、AABB 索引构建和最近射线交点计算。
 * @note RMUC 赛场的高地、坡道、台阶可由 CAD 切成几万个小三角形。若每条 ToF 射线都挨个检查，
 *       计算量会随面数增长。BVH 像套娃快递箱：一开始用沿 ENU 坐标轴摆放的大盒子包住全场，
 *       再分成一个个小盒子。射线没碰到某个盒子，就能连里面所有面一起跳过。
 */
#include "terrain.hpp" // 地图文件与射线查询接口。
#include <Eigen/Geometry> // 用叉乘检查三角形面积、求交和计算法向。
#include <algorithm> // 比较盒边界、交换区间端点、按中位数切分。
#include <cmath> // 判断浮点数是否有限以及方向是否接近平行。
#include <cstring> // 比对文件魔数，复制浮点数的原始位图。
#include <fstream> // 以二进制读写地形。
#include <limits> // 浮点格式与边界初值。
#include <numeric> // 生成从 0 开始的连续三角形编号。
#include <stdexcept> // 用明确的异常说明文件或几何出了什么问题。

namespace onboard::localization { // 供机载估计器查询 ENU 地图。
namespace { // 文件布局和盒子求交只在本文件使用。

/* ===================== 地图格式与索引约束 ===================== */
constexpr size_t kMaxTriangles = 1000000; // 文件面数的上限，限制读入时的分配规模。
constexpr uint32_t kLeafTriangleLimit = 8; // 最小一层盒子最多装 8 个面，命中盒子时才逐面精算。
constexpr int kNodeVisitLimit = 4096; // 单束射线最多处理的盒子数，限制最坏耗时。
/** @brief .rmtmap 的 40 字节文件头；之后依次是面（36 B/面）、盒子（32 B/个）和阈值（8 B/面）。 */
struct CompactHeader {
    char magic[8]; ///< 固定识别串，含末尾的空字符。
    uint32_t version, triangles, nodes, leaf_limit, flags, reserved[3]; ///< 版本、面数、节点数、叶子面数上限、格式标志、预留字。
};
constexpr char kCompactMagic[8] = {'R', 'M', 'T', 'M', 'A', 'P', '1', '\0'}; // 按这 8 个字节识别预构建地图。
constexpr uint32_t kCompactVersion = 1; // 当前读写的布局版本。
constexpr uint32_t kCompactFlagThresholdsFloat64 = 1u; // 阈值数组中的每项为 float64。
constexpr size_t kCompactTriangleBytes = sizeof(float) * 9; // 三点各存三个 float32 坐标，不存法向。
constexpr size_t kCompactNodeBytes = 32; // 两个盒角和两个索引字段的磁盘步长，字节。

/* ===================== Slab 平板法：射线与盒子 ===================== */

/** @brief 把盒子在一个轴上看成两块平行挡板，算出光路何时进入、何时离开两板之间。 */
inline void slabAxis(double _low, double _high, double _origin, double _inverse, double& _near, // 当前轴的边界、起点、方向倒数和总进入参数。
                     double& _far) { // 当前三个轴共同允许的最晚离开参数。
    double lo = (_low - 1e-6 - _origin) * _inverse, hi = (_high + 1e-6 - _origin) * _inverse; // 在两板各外放 1 μm，代入起点+t×方向求穿过平板的 t。
    if (lo > hi) { // 射线朝负方向时会先碰高坐标侧的平板。
        std::swap(lo, hi); // 排完序后 lo 才是进入、hi 才是离开。
    }
    _near = std::max(_near, lo); // tmin：取各轴进入参数中较晚的一个，确保已经进入全部平板。
    _far = std::min(_far, hi); // tmax：取较早的离开参数，出任何一对平板都算离开盒子。
}

/** @brief 取 X/Y/Z 三对平板的参数区间交集；交集为空就没碰到盒子。 */
bool boxHit(const Eigen::Vector3f& low, const Eigen::Vector3f& high, const Eigen::Vector3d& origin, // 盒角及射线起点均在 ENU，m。
            const Eigen::Vector3d& inverse_ray, int parallel_mask, double far, double& near) { // 复用每条射线预先算好的倒数与近零方向掩码。
    near = 0; // t 从起点往前计；起点在盒内时，最早可从 t=0 开始。
    if (parallel_mask == 0) { // 三个轴都能直接计算交点，不必逐轴判断是否平行。
        for (int a = 0; a < 3; ++a) { // 逐轴收紧 [near,far]，其中 far 初始为当前搜索上限。
            slabAxis(low(a), high(a), origin(a), inverse_ray(a), near, far); // 合并当前轴可留在盒内的参数范围。
            if (near > far) { // 刚进入某方向的平板前，已经离开了另一对平板。
                return false; // 不可能同时处在三对平板之间，整箱跳过。
            }
        }
        return true; // 三轴区间仍有交集；near == far 擦边也保留。
    }
    for (int a = 0; a < 3; ++a) { // 有近似平行的轴时，逐轴区分两种情况。
        if (parallel_mask & (1 << a)) { // 该方向分量近似为零，不用它做除法。
            if (origin(a) < low(a) - 1e-6 || origin(a) > high(a) + 1e-6) { // 光路在该轴几乎不挪动，起点还落在两板之外。
                return false; // 沿射线走下去也进不来。
            }
            continue; // 光路已经夹在两板中，这个轴不限制 t。
        }
        slabAxis(low(a), high(a), origin(a), inverse_ray(a), near, far); // 非平行轴仍需与已有区间求交。
        if (near > far) { // 没有同时满足各轴的 t。
            return false; // 不进入该盒子。
        }
    }
    return true; // t 的公共范围非空，允许继续查盒内的内容。
}
} // namespace

/* ===================== 原始网格载入与整理 ===================== */

TerrainMap::TerrainMap(std::vector<Triangle> triangles) { // 只有顶点、没有树时，从头整理网格并建 BVH。
    if (triangles.empty() || triangles.size() > kMaxTriangles) { // 至少要有一个面，也不能超过索引支持的规模。
        throw std::invalid_argument("terrain triangle count must be 1..1000000"); // 提示地图导出时的面数范围。
    }
    for (const auto& t : triangles) { // 每个三角形单独检查三个 ENU 顶点。
        for (const auto& p : t) { // 顶点中任一轴不可靠都不能拿来撑盒边。
            if (!p.allFinite() || p.cwiseAbs().maxCoeff() > 100000) { // 拒绝非有限坐标及绝对值超出 100000 m 的坐标。
                throw std::invalid_argument("terrain vertex invalid"); // 不让非法坐标进入包围盒或求交运算。
            }
        }
        const Eigen::Vector3d a = (t[1] - t[0]).cast<double>(), b = (t[2] - t[0]).cast<double>(); // 取从同一顶点伸出的两条边。
        if (a.cross(b).squaredNorm() > 1e-16) { // 叉乘长度等于两倍面积；平方检查无需开方，过滤细到近乎线段的面。
            triangles_.push_back(t); // 保留能可靠定义平面和法向的面。
        }
    }
    if (triangles_.empty()) { // 所有面都塌成线或点时没有可供测距的表面。
        throw std::invalid_argument("terrain has no nondegenerate faces"); // 停止加载，不造空的根盒子。
    }
    order_.resize(triangles_.size()); // 建树时先搬面编号，不在递归中反复搬顶点。
    std::iota(order_.begin(), order_.end(), 0); // 根盒子从完整的面编号 0～N-1 开始。
    size_t leaf_capacity = 1; // 从只有一层叶子盒开始估算中位数二分所需的节点容量。
    while (leaf_capacity * kLeafTriangleLimit < triangles_.size()) { // 当前层容不下所有面时，估算再分一层。
        leaf_capacity *= 2; // 每个内部盒恰好分为两个子盒。
    }
    nodes_.reserve(2 * leaf_capacity - 1); // 完整二叉树共有 2×叶子数−1 个盒子，提前分配避免反复扩容。
    build(0, order_.size()); // 建出覆盖全图的根盒，再递归拆成更小的盒子。
    std::vector<Triangle> reordered; // 建完树后按叶子的访问顺序排成连续面数组。
    reordered.reserve(triangles_.size()); // 每个通过检查的面在这里占一个槽。
    for (const auto index : order_) { // 按建树时排好的编号逐个取面。
        reordered.push_back(triangles_[index]); // 同一叶子的面落进同一段连续内存。
    }
    triangles_.swap(reordered); // 正式面数组改为叶子顺序，旧数组离开函数时释放。
    std::vector<uint32_t>().swap(order_); // 以后按叶子范围直接查面，释放临时编号表的内存。
    parallel_thresholds_.reserve(triangles_.size()); // 为每个面预留一个近似平行判定阈值。
    for (const auto& triangle : triangles_) { // 按重排后的面顺序计算，使阈值和面下标一一对应。
        const Eigen::Vector3d vertex = triangle[0].cast<double>(); // 用第一个顶点作为两条边的共同起点，ENU，m。
        const Eigen::Vector3d e1 = triangle[1].cast<double>() - vertex, // 第一条边从顶点 a 指向 b，m。
                              e2 = triangle[2].cast<double>() - vertex; // 第二条边从顶点 a 指向 c，m。
        parallel_thresholds_.push_back(1e-10 * e1.norm() * e2.norm()); // 容差按两条边的长度缩放，避免大面小面共用一个绝对阈值。
    }
}

std::shared_ptr<const TerrainMap> TerrainMap::load(const std::filesystem::path& path) { // 先看文件魔数，不凭扩展名选解码方式。
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559); // 原始坐标使用 IEEE-754 float32 位图。
    std::ifstream file(path, std::ios::binary | std::ios::ate); // 打开时先停在文件尾，便于判断长度。
    if (!file) { // 无法打开时没有可供解析的顶点。
        throw std::runtime_error("cannot read terrain: " + path.string()); // 带路径报错，方便定位配置或文件问题。
    }
    const auto bytes = file.tellg(); // 当前停在末尾，偏移就是文件总字节数。
    if (bytes >= static_cast<std::streamoff>(sizeof(kCompactMagic))) { // 文件至少有 8 字节才能检查紧凑格式的魔数。
        char magic[sizeof(kCompactMagic)]{}; // 保存文件开头的固定长度识别字段。
        file.seekg(0); // 从文件头读取魔数。
        if (file.read(magic, sizeof(magic)) && // 先确认读满魔数字节。
            std::memcmp(magic, kCompactMagic, sizeof(kCompactMagic)) == 0) { // 连末尾空字符一起逐字节比较。
            return loadCompact(path); // 识别为紧凑文件后交给专用加载器，出错也不退回按顶点解析。
        }
    }
    if (bytes <= 0 || bytes % 36 != 0 || bytes / 36 > static_cast<std::streamoff>(kMaxTriangles)) { // 原始文件不带头，三顶点共 36 字节。
        throw std::runtime_error("terrain must be raw little-endian float32 Nx3x3, 1..1000000 faces"); // 提示正确的端序、尺寸和面数。
    }
    file.seekg(0); // 原始文件第一个字节就是第一个坐标的低字节。
    std::vector<Triangle> triangles(static_cast<size_t>(bytes / 36)); // 文件长度给出面数，一次分配全部顶点槽。
    for (auto& t : triangles) { // 按文件顺序读面，不留空隙。
        for (auto& p : t) { // 每面依次读三个顶点。
            for (int a = 0; a < 3; ++a) { // 每个顶点按 ENU 的 X、Y、Z 读坐标。
                unsigned char b[4]; // 先读单个 float32 的四个原始字节。
                if (!file.read(reinterpret_cast<char*>(b), 4)) { // 要求每个坐标都读足四字节。
                    throw std::runtime_error("terrain truncated"); // 文件被截断时不使用部分网格。
                }
                uint32_t word = // 用固定端序拼出 IEEE-754 位图，不依赖主机字节序。
                    uint32_t(b[0]) | (uint32_t(b[1]) << 8) | (uint32_t(b[2]) << 16) | (uint32_t(b[3]) << 24); // 第一个文件字节放最低位，后面三个依次上移。
                float value; // 将位图解释为浮点坐标。
                std::memcpy(&value, &word, 4); // 复制位图而不是数值转换，否则整数位图会被当成坐标值。
                p(a) = value; // 写入当前点的 ENU 轴，m。
            }
        }
    }
    return std::make_shared<const TerrainMap>(std::move(triangles)); // 接管顶点，检查退化面并就地构建 BVH。
}

/* ===================== .rmtmap：保存并加载现成的树 ===================== */

// 预构建的树可以由离线工具按 SAH 切分，也可以由本文件的中位数切分得到。
// SAH 会试多个切口，让「左盒表面积×面数 + 右盒表面积×面数」尽量小：
// 盒子越紧，光束照到空处却误入盒子的机会越低；装得越少，光束进盒后可能要检查的面也越少。
// 文件保存的是切完的面和树，不用在上电时再找切口或为每面重算阈值。
TerrainMap::TerrainMap(std::vector<Triangle> triangles, std::vector<Node> nodes, // 已按叶子排好的面和盒子。
                       std::vector<double> parallel_thresholds) // 离线或建树时预先算好的每面阈值。
    : triangles_(std::move(triangles)), parallel_thresholds_(std::move(parallel_thresholds)), // 接管读入的数组，不复制。
      nodes_(std::move(nodes)) { // 原样接管树，无需再创建临时面编号。
    if (triangles_.empty() || nodes_.empty() || parallel_thresholds_.size() != triangles_.size()) { // 空数组或阈值错位都不能安全求交。
        throw std::invalid_argument("prebuilt terrain arrays are inconsistent"); // 在地图对外可用前拒绝不一致的数据。
    }
}

bool TerrainMap::saveCompact(const std::filesystem::path& path) const { // 文件布局直接对应内存里已排好的四段数据。
    static_assert(sizeof(Node) == kCompactNodeBytes, "terrain node must be 32 bytes"); // 盒子内存布局必须符合磁盘步长。
    static_assert(sizeof(CompactHeader) == 40, "compact header must be 40 bytes"); // 文件头不能因编译器对齐而改变大小。
    static_assert(sizeof(Triangle) == 36, "terrain triangle must be 36 bytes"); // 一面必须正好是九个连续坐标。
    static_assert(sizeof(float) == 4 && sizeof(double) == 8 && std::numeric_limits<double>::is_iec559, // 坐标和阈值按 4 与 8 字节保存。
                  "compact terrain requires IEEE-754 float32/float64"); // 浮点布局不符时停止编译，防止产生不兼容文件。
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__) // 能识别目标端序时，挡住大端直写。
    throw std::runtime_error("compact terrain requires a little-endian host"); // 直接写内存，不逐字段换端。
#endif // 支持的目标按小端布局继续写入。
    CompactHeader header{}; // 从全零开始填写，预留字保持为零。
    std::memcpy(header.magic, kCompactMagic, sizeof(kCompactMagic)); // 写齐 8 字节识别串。
    header.version = kCompactVersion; // 声明后续字段采用的版本。
    header.triangles = static_cast<uint32_t>(triangles_.size()); // 记录面数，同时决定阈值数组的长度。
    header.nodes = static_cast<uint32_t>(nodes_.size()); // 记录树节点数，以便读出节点段。
    header.leaf_limit = kLeafTriangleLimit; // 声明每个叶子允许存放的最大面数。
    header.flags = kCompactFlagThresholdsFloat64; // 声明末段的阈值按 float64 读取。
    std::ofstream file(path, std::ios::binary | std::ios::trunc); // 重新生成整个文件，避免旧尾部残留。
    if (!file) { // 输出路径不存在或不可写时无法保存。
        return false; // 由调用者决定如何处理写入失败。
    }
    file.write(reinterpret_cast<const char*>(&header), sizeof(header)); // 读取端先从文件头获知各段的大小。
    file.write(reinterpret_cast<const char*>(triangles_.data()), // 点坐标已经按各叶子的范围排好。
               static_cast<std::streamsize>(triangles_.size() * kCompactTriangleBytes)); // 每个面写 36 字节。
    file.write(reinterpret_cast<const char*>(nodes_.data()), // 节点已带盒角和孩子编号，不用还原指针。
               static_cast<std::streamsize>(nodes_.size() * kCompactNodeBytes)); // 每个节点写 32 字节。
    file.write(reinterpret_cast<const char*>(parallel_thresholds_.data()), // 写入逐面预先算好的平行判定阈值。
               static_cast<std::streamsize>(parallel_thresholds_.size() * sizeof(double))); // 每个面写一个 8 字节的数。
    return file.good(); // 反映上述写操作完成后的流状态。
}

std::shared_ptr<const TerrainMap> TerrainMap::loadCompact(const std::filesystem::path& path) { // 按写入顺序直接加载完整数组。
    static_assert(sizeof(Node) == kCompactNodeBytes, "terrain node must be 32 bytes"); // 本机盒子数组步长须匹配文件。
    static_assert(sizeof(CompactHeader) == 40, "compact header must be 40 bytes"); // 文件头字段不能因本机对齐而错位。
    static_assert(sizeof(Triangle) == 36, "terrain triangle must be 36 bytes"); // 每个面的顶点块须为 36 字节。
    static_assert(sizeof(float) == 4 && sizeof(double) == 8 && std::numeric_limits<float>::is_iec559 && // 顶点以 IEEE-754 float32 解读。
                      std::numeric_limits<double>::is_iec559, // 平行判定阈值以 IEEE-754 float64 解读。
                  "compact terrain requires IEEE-754 float32/float64"); // 编译时防止浮点格式不匹配。
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__) // 能识别目标端序时，只允许小端按原样读入。
    throw std::runtime_error("compact terrain requires a little-endian host"); // 大端直接读入会让坐标、阈值和索引错乱。
#endif // 支持的目标按小端布局继续读取。
    std::ifstream file(path, std::ios::binary | std::ios::ate); // 先停在文件末尾检查总长。
    if (!file) { // 找不到文件或无读取权限。
        throw std::runtime_error("cannot read compact terrain: " + path.string()); // 回报无法读取的实际路径。
    }
    const auto bytes = file.tellg(); // 文件尾偏移就是总字节数。
    if (bytes < static_cast<std::streamoff>(sizeof(CompactHeader))) { // 文件连固定头部都放不下。
        throw std::runtime_error("compact terrain is truncated"); // 不根据残缺头部推测数组长度。
    }
    file.seekg(0); // 回到第一字节读取头部。
    CompactHeader header{}; // 开始检查时不混入未初始化的字段。
    if (!file.read(reinterpret_cast<char*>(&header), sizeof(header))) { // 必须一次读足完整头部。
        throw std::runtime_error("compact terrain header unreadable"); // 拒绝有 I/O 错误的地图。
    }
    if (std::memcmp(header.magic, kCompactMagic, sizeof(kCompactMagic)) != 0 || // 校验 8 字节识别串。
        header.version != kCompactVersion) { // 魔数匹配也必须检查布局版本。
        throw std::runtime_error("compact terrain magic or version mismatch"); // 未知布局不能按本机结构体读。
    }
    if (header.flags != kCompactFlagThresholdsFloat64) { // 当前只认识阈值使用 float64 的这一种标志组合。
        throw std::runtime_error("compact terrain flags unsupported"); // 不按猜测读取末段。
    }
    if (header.triangles == 0 || header.triangles > kMaxTriangles || header.nodes == 0 || // 至少有一个面和一个根节点，且面数不能超限。
        header.leaf_limit == 0 || header.leaf_limit > kLeafTriangleLimit) { // 每个叶子须能放面，也不能超过查询端支持的上限。
        throw std::runtime_error("compact terrain counts out of range"); // 先验计数再分配，避免损坏字段影响内存。
    }
    if (header.nodes > 2ull * header.triangles - 1) { // 每个内部节点有两个孩子，每个叶子至少一面，所以树至多 2N−1 个节点。
        throw std::runtime_error("compact terrain node count exceeds tree bound"); // 在分配节点数组前拒绝超出树上限的计数。
    }
    const size_t expected = sizeof(CompactHeader) + // 总字节数先算入 40 字节文件头。
                            static_cast<size_t>(header.triangles) * kCompactTriangleBytes + // 顶点块按三角形数计。
                            static_cast<size_t>(header.nodes) * kCompactNodeBytes + // 盒子块按节点数计。
                            static_cast<size_t>(header.triangles) * sizeof(double); // 每个面还要有一个阈值。
    if (static_cast<size_t>(bytes) != expected) { // 少数据或混入额外尾部都意味着布局不匹配。
        throw std::runtime_error("compact terrain size mismatch"); // 不读取边界不明的数组。
    }

    // 三段数据各读一次，直接落进供查询使用的最终数组。
    std::vector<Triangle> triangles(header.triangles); // 按已检查的面数一次分配。
    if (!file.read(reinterpret_cast<char*>(triangles.data()), // 面已经按叶子排列，读入后不用重排。
                   static_cast<std::streamsize>(triangles.size() * kCompactTriangleBytes))) { // 要求顶点块读足。
        throw std::runtime_error("compact terrain triangles unreadable"); // 顶点缺失时禁止查询。
    }
    std::vector<Node> nodes(header.nodes); // 按已检查的节点数为整棵树分配内存。
    if (!file.read(reinterpret_cast<char*>(nodes.data()), // 整个节点数组已包含盒角和孩子编号。
                   static_cast<std::streamsize>(nodes.size() * kCompactNodeBytes))) { // 要求盒子块读足。
        throw std::runtime_error("compact terrain nodes unreadable"); // 缺了节点可能让遍历掉进无效索引。
    }
    std::vector<double> thresholds(header.triangles); // 每个三角形配一个阈值。
    if (!file.read(reinterpret_cast<char*>(thresholds.data()), // 阈值块可直接读取，不必为每个三角形现场算边长。
                   static_cast<std::streamsize>(thresholds.size() * sizeof(double)))) { // 要求最后一段读足。
        throw std::runtime_error("compact terrain thresholds unreadable"); // 缺失阈值无法判断射线是否几乎平行。
    }

    // 逐项检查各数组，不另建副本。
    for (const auto& triangle : triangles) { // 文件布局对了，还要确认顶点数值可用。
        for (const auto& point : triangle) { // 每个面检查三个 ENU 点。
            if (!point.allFinite() || point.cwiseAbs().maxCoeff() > 100000) { // 与原始网格一样限制坐标的有限性和范围。
                throw std::runtime_error("compact terrain vertex invalid"); // 报出顶点段含非法坐标。
            }
        }
    }
    for (const auto threshold : thresholds) { // 检查每面的平行判定阈值。
        if (!std::isfinite(threshold) || threshold < 0.0) { // 阈值用于比较绝对值，必须是非负有限数。
            throw std::runtime_error("compact terrain threshold invalid"); // 不让损坏的阈值参与分母检查。
        }
    }
    const size_t triangle_count = triangles.size(); // 后续用实际面数组长度查叶子是否越界。
    for (size_t index = 0; index < nodes.size(); ++index) { // 按节点编号检查盒子及其内部引用。
        const Node& node = nodes[index]; // 当前检查的盒子。
        if (!node.low.allFinite() || !node.high.allFinite() || (node.low.array() > node.high.array()).any()) { // 每轴最低坐标不能比最高坐标大。
            throw std::runtime_error("compact terrain node box invalid"); // 损坏盒子不能用于平板法。
        }
        if (node.second > 0) { // 正值说明这是叶子，first/count 指向一段连续的三角形。
            if (node.second > static_cast<int32_t>(kLeafTriangleLimit) || // 叶子的工作量须符合查询端的上限。
                static_cast<size_t>(node.first) + static_cast<size_t>(node.second) > triangle_count) { // 半开区间的尾端不能超出面数组。
                throw std::runtime_error("compact terrain leaf range invalid"); // 发现非法范围时不开放查询。
            }
            continue; // 叶子不保存子节点，转去检查下一个盒子。
        }
        if (node.second == 0) { // 零既不是正的面数，也不能表示有效的右孩子。
            throw std::runtime_error("compact terrain node has no children"); // 不能按内部盒子解码。
        }
        if (node.second == std::numeric_limits<int32_t>::min()) { // 这个负值的相反数无法用 int32_t 表示，不接受它作编码。
            throw std::runtime_error("compact terrain child index invalid"); // 报出右孩子编码超限。
        }
        const uint32_t left = node.first; // 内部盒的 first 直接存左孩子编号。
        const uint32_t right = static_cast<uint32_t>(-static_cast<int64_t>(node.second)); // 先扩到 64 位，再取反得到右孩子编号。
        if (left <= index || right <= index || left >= nodes.size() || right >= nodes.size()) { // 孩子必须在数组内且排在父亲之后，路径只能向后走，不能绕回去。
            throw std::runtime_error("compact terrain child index invalid"); // 拒绝循环、回指和越界索引。
        }
    }
    return std::shared_ptr<const TerrainMap>( // 检查结束后才交出供估计器共享的只读地图。
        new TerrainMap(std::move(triangles), std::move(nodes), std::move(thresholds))); // 三个已有缓冲被接管，不重建树或复制网格。
}

/* ===================== 原始网格的中位数 BVH ===================== */

uint32_t TerrainMap::build(uint32_t begin, uint32_t end) { // 只处理面编号表的 [begin,end) 这一段。
    Node node; // 当前盒先按叶子填写，真的分出孩子时再改索引字段。
    node.low = Eigen::Vector3f::Constant(std::numeric_limits<float>::infinity()); // 从正无穷开始往下找各轴最小值。
    node.high = -node.low; // 从负无穷开始往上找各轴最大值。
    node.first = begin; // 若最后保留为叶子，这是连续面区间的起点。
    node.second = static_cast<int32_t>(end - begin); // 若不再拆分，正值就是盒里的面数。
    for (uint32_t i = begin; i < end; ++i) { // 盒子必须包住当前组的全部面。
        for (const auto& p : triangles_[order_[i]]) { // 重心只用来分堆，算盒边必须看每个顶点。
            node.low = node.low.cwiseMin(p); // 每轴最低坐标撑出盒子的低角，ENU，m。
            node.high = node.high.cwiseMax(p); // 每轴最高坐标撑出盒子的高角，ENU，m。
        }
    }
    const uint32_t id = nodes_.size(); // 先取父盒编号，接下来的孩子编号就一定比它大。
    nodes_.push_back(node); // 递归前先给这个盒子占一个数组槽，根盒是编号 0。
    if (end - begin > kLeafTriangleLimit) { // 面太多就拆成两堆，避免照进一个大盒子后仍要查很多面。
        Eigen::Index axis; // 记录 X、Y、Z 中哪一轴适合把当前盒沿长向切开。
        (node.high - node.low).maxCoeff(&axis); // 用盒角相减得到长宽高，取最长的方向。
        const auto mid = begin + (end - begin) / 2; // 让两堆各分到近一半的面；不是沿盒子的几何中心平分。
        std::nth_element( // 只把面分到中位数的两侧，不必把盒里的面完全排序。
            order_.begin() + begin, order_.begin() + mid, order_.begin() + end, [&](uint32_t a, uint32_t b) { // 在当前半开区间内比较两个面的重心。
                const auto& x = triangles_[a]; // 第一个面的三个顶点。
                const auto& y = triangles_[b]; // 第二个面的三个顶点。
                return x[0](axis) + x[1](axis) + x[2](axis) < y[0](axis) + y[1](axis) + y[2](axis); // 重心为坐标和除以 3；两边同除无须真的算。
            }); // 原网格不搬动，只改编号表的次序。
        const auto left = build(begin, mid), right = build(mid, end); // 每堆各自套一层盒，递归到每盒最多 8 面。
        nodes_[id].first = left; // 改成内部盒布局，保存左孩子编号。
        nodes_[id].second = -static_cast<int32_t>(right); // 用负号表示这里保存右孩子编号而不是三角形数量。
    }
    return id; // 上一层用编号找到这个盒子。
}

/* ===================== 近盒优先的最近表面查询 ===================== */

bool TerrainMap::raycast(const Eigen::Vector3d& origin, const Eigen::Vector3d& ray, double max_depth, // 射线写成 ENU 起点 + t×方向。
                         Hit& hit) const { // 仅在返回 true 时，交点与法向才可使用。
    if (nodes_.empty() || !origin.allFinite() || !ray.allFinite() || !std::isfinite(max_depth) || // 搜索前先排除空地图及非法几何量。
        max_depth <= 0) { // 射线从起点向前走，必须有一段正的搜索范围。
        return false; // 没有合法的范围可遍历。
    }
    const double ray_norm = ray.norm(); // 保留 ToF 的原方向尺度，用长度缩放平行判定阈值。
    if (ray_norm < 1e-9) { // 长度近零的方向不能确定一条有效光路。
        return false; // 不拿近零方向做后续的除法。
    }
    Eigen::Vector3d inverse_ray = Eigen::Vector3d::Zero(); // 一条射线只算一次三方向的倒数，查多个盒时反复用乘法。
    int parallel_mask = 0; // 每个轴用一位记录该方向分量是否近零。
    for (int axis = 0; axis < 3; ++axis) { // 为 Slab 盒测试准备 X、Y、Z 三轴参数。
        if (std::abs(ray(axis)) < 1e-12) { // 该轴分量太小，按平行于这一对平板处理。
            parallel_mask |= 1 << axis; // 标记该轴，盒测试不使用它的倒数。
        } else { // 其余方向可安全计算倒数。
            inverse_ray(axis) = 1 / ray(axis); // 把逐盒的除法提到这里。
        }
    }
    double root_near; // 如果射线进入根盒，这里保存它最早进入的 t。
    if (!boxHit(nodes_[0].low, nodes_[0].high, origin, inverse_ray, parallel_mask, max_depth, root_near)) { // 先测能不能碰到包住全场的大盒子。
        return false; // 连外盒都碰不到，无需测试里面任何一个面。
    }
    /** @brief 排队等待查看的盒子，缓存入盒参数以便稍后剪枝。 */
    struct Visit {
        uint32_t node; ///< 盒子在节点数组中的编号。
        double near; ///< 射线最早进入该盒的 t；ToF 中是轴向深度，m。
    };
    std::array<Visit, 64> stack; // 用固定大小的显式栈代替递归；每个槽在压入时赋值，不读取空槽。
    size_t pending = 1; // 一开始只有根盒等待查看，栈当前有一项。
    stack[0] = {0, root_near}; // 根盒已经通过范围检查，直接压栈。
    int visits = 0; // 记录弹出处理的盒子数，用来限制单束射线的工作量。
    bool found = false; // 盒子命中不代表真的照到了里面某个面。
    double best = max_depth; // 还没碰到面时，按传感器或调用者提供的上限找。
    while (pending) { // 栈清空前，仍有可能藏着更近表面的盒子。
        if (++visits > kNodeVisitLimit) { // 限制路径复杂时的单次查询耗时。
            return false; // 提前停下时未证明已有交点最近，不能把它交给融合。
        }
        const auto visit = stack[--pending]; // 后进先出：取栈顶并回收这一槽。
        if (visit.near > best) { // 盒子入栈后可能已找到更近表面；它的入口比该表面还远。
            continue; // 里面的面不可能更近，整箱跳过，不再算一遍 Slab。
        }
        const auto& n = nodes_[visit.node]; // 用缓存的编号取出盒角和孩子或面范围。
        if (n.second <= 0) { // 内部盒只管两个子盒，不直接容纳供精算的面。
            const uint32_t left = n.first, right = static_cast<uint32_t>(-static_cast<int64_t>(n.second)); // 左编号直取，右编号由负值还原。
            double a, b; // 左、右盒各自最早进入的 t，只有各自命中时才使用。
            const auto& l = nodes_[left]; // 左盒提供自身的坐标边界。
            const auto& r = nodes_[right]; // 右盒独立试光路，两个子盒都可能被命中。
            const bool hl = boxHit(l.low, l.high, origin, inverse_ray, parallel_mask, best, a), // 左盒只搜索到已知最近深度。
                       hr = boxHit(r.low, r.high, origin, inverse_ray, parallel_mask, best, b); // 右盒同样先用便宜的 Slab 检查。
            if (pending + 2 > stack.size()) { // 按两个孩子都入栈的情况预留空间。
                return false; // 栈容量不足时不返回未确认最近的结果。
            }
            // 近盒最后压入、放在栈顶。先找到近处表面就能缩短 best，其他盒子弹出时可能直接跳过。
            if (hl && hr) { // 两个子盒都碰到时才比较谁先进入。
                if (a < b) { // 左盒入口更近。
                    stack[pending++] = {right, b}; // 远的右盒先压到下面。
                    stack[pending++] = {left, a}; // 近的左盒后压，下一轮先弹出。
                } else { // 右盒更近或两者入口相同。
                    stack[pending++] = {left, a}; // 左盒先放下层，等查完右盒再考虑。
                    stack[pending++] = {right, b}; // 右盒最后压到栈顶，优先查它。
                }
            } else if (hl) { // 只进入左盒。
                stack[pending++] = {left, a}; // 右盒连里面的面一起跳过。
            } else if (hr) { // 只进入右盒。
                stack[pending++] = {right, b}; // 左盒连里面的面一起跳过。
            }
            continue; // 内部盒处理完毕，回栈顶取下一盒。
        }
        const uint32_t leaf_begin = n.first, leaf_count = static_cast<uint32_t>(n.second); // 到了最底层盒才取连续面区间。
        for (uint32_t i = leaf_begin; i < leaf_begin + leaf_count; ++i) { // 只精算这个叶子内的少量三角形。
            const auto& t = triangles_[i]; // 取出 ENU 三点 a、b、c，不需要预存法向。
            const Eigen::Vector3d v = t[0].cast<double>(); // a 作平面上的起点；求交时用 double 降低舍入误差。
            const Eigen::Vector3d e1 = t[1].cast<double>() - v, e2 = t[2].cast<double>() - v; // 从 a 指向 b、c 的两根边向量，m。
            // Möller–Trumbore：同一个交点既在光路 origin+d×ray 上，也在三角面 v+u×e1+w×e2 上。
            // u、w 有点像沿两条边各走的比例。它们都非负，且两者和不超过 1，才能留在三角形内。
            const Eigen::Vector3d p = ray.cross(e2); // 叉乘得到垂直于射线与第二条边的方向，为提取第一条边的比例作准备。
            const double det = e1.dot(p); // 第一条边在 p 上的投影按 p 的长度缩放；所得标量是求解三个未知量共用的分母。
            if (std::abs(det) < parallel_thresholds_[i] * ray_norm) { // 按边长和光线长度缩放；分母近零时射线与面几乎平行。
                continue; // 划过平面或贴着平面走都不给出可靠深度；不拿小分母做除法。
            }
            const Eigen::Vector3d s = origin - v; // 从顶点 a 指到射线起点，两种写法之间的位置差，m。
            const double inverse_det = 1 / det; // 同一分母取一次倒数，后面求 u、w、d 直接乘。
            const double u = s.dot(p) * inverse_det; // 点乘消掉与 p 垂直的射线和第二条边，留下沿第一条边的比例。
            if (u < -1e-7) { // 符号表明交点越过从 a 指向 c 的那条边；边缘给一点容差。
                continue; // 交点在三角面所在的平面上，但不在这个三角形里。
            }
            const Eigen::Vector3d q = s.cross(e1); // 叉乘得到垂直于起点差与第一条边的辅助向量。
            const double w = ray.dot(q) * inverse_det; // 用射线在 q 上的点积，求沿第二条边的比例。
            if (w < -1e-7 || u + w > 1 + 1e-7) { // w<0 跨过 a-b 边；u+w>1 跨过 b-c 边，均留舍入容差。
                continue; // 交点没落在三角形范围内。
            }
            const double d = e2.dot(q) * inverse_det; // 剩下的点积解出光路参数；光轴分量为 1 时即 ToF 轴向深度，m。
            if (d < 1e-6 || d > best) { // 跳过身后、极贴起点或比当前搜索上限还远的交点。
                continue; // 这个面不能替换目前的最近结果。
            }
            best = d; // 用新交点缩短搜索范围，之后能跳过更多远盒。
            found = true; // 至少有一个实际三角形被击中。
            hit.depth_m = d; // 记录可和 ToF 观测对比的轴向深度，m。
            hit.point = origin + d * ray; // 沿光路走到该 t，求出 ENU 命中点，m。
            hit.normal = e1.cross(e2).normalized(); // 两边叉乘得垂直于面的方向，再除以长度；正反取决于 a、b、c 的绕序。
        }
    }
    return found; // 栈已清空；若命中，剩余盒子都查过或已证明不可能更近。
}
// 统计数组已预留的空间，便于估算机载内存占用。
size_t TerrainMap::storageBytes() const {
    return triangles_.capacity() * sizeof(Triangle) + order_.capacity() * sizeof(uint32_t) + // 顶点和建树临时顺序表，字节。
           nodes_.capacity() * sizeof(Node) + parallel_thresholds_.capacity() * sizeof(double); // 盒子数组和每面的阈值数组，字节。
}
} // namespace onboard::localization
