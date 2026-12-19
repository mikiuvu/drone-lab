/**
 * @file terrain.hpp
 * @brief 静态三角网格载入、包围盒索引和轴向深度射线查询。
 * @note 将 RMUC 赛场的高地、斜坡和台阶从 CAD 切成小三角形，用 ToF 射线寻找最先照到的表面。
 */
#pragma once // 同一编译单元只声明一次地图接口。

#include <Eigen/Core> // 顶点、盒角、交点和法向的三维向量。
#include <array> // 每张三角形恰有三个顶点。
#include <cstddef> // 数组长度和内存用量的 size_t。
#include <filesystem> // 地图文件路径。
#include <memory> // 多个使用者共享同一份只读地图。
#include <vector> // 按地图大小保存三角形和索引。

namespace onboard::localization { // 地图由机载定位估计器使用。

/* ===================== 紧凑地图和射线查询 ===================== */

/**
 * @brief 将 ENU 三角网格装进层层相套的盒子（BVH），射线没有碰到的盒子可整箱跳过。
 * @note 射线像手电筒照出的一条光路：起点 + t × 方向。方向为单位向量时 t 是沿射线的距离；
 *       ToF 使用光学轴分量为 1 的方向，t 则是沿光轴量出的深度，单位均为 m。
 */
class TerrainMap {
public: // 读写地图文件以及查询最近表面。
    using Triangle = std::array<Eigen::Vector3f, 3>; // a、b、c 三个 ENU 顶点，m；求交时升为 double。
    /** @brief 射线找到的最近表面；法向只在命中时由三点的绕序算出，不随顶点存盘。 */
    struct Hit {
        double depth_m{0}; ///< 射线参数 t；ToF 方向的光轴分量为 1 时为轴向深度，m。
        Eigen::Vector3d point, normal; ///< point 为 ENU 命中位置（m），normal 为 ENU 单位面法向（无量纲）。
    };
    /**
     * @brief 校验顶点，丢弃塌成直线或点的面，并按重心中位数构建空间索引。
     * @param triangles 1～1000000 个 ENU 三角形；非法数据或全部退化时抛异常。
     */
    explicit TerrainMap(std::vector<Triangle> triangles);
    /**
     * @brief 加载地形：按文件头自动区分原始顶点数组与预构建紧凑索引。
     * @param path 无文件头的 N×3×3 float32 顶点文件（每面 36 字节，坐标单位 m），
     *             或包含预构建树的 .rmtmap 文件。
     * @return 可共享的只读地图；读取、格式或数据检查失败时抛异常。
     * @note 紧凑文件以 "RMTMAP1" 开头，识别后由 loadCompact 读取；扩展名不参与判断。
     */
    static std::shared_ptr<const TerrainMap> load(const std::filesystem::path& path);
    /**
     * @brief 加载预构建 BVH 的紧凑地形文件。
     * @param path 文件头之后依次为三角形、树节点和每面的平行判定阈值。
     * @return 可共享的只读地图；文件头、尺寸或数组内容未通过检查时抛异常。
     * @note 三个数组直接读进最终缓冲，上电时不用重新切分网格或建树。
     */
    static std::shared_ptr<const TerrainMap> loadCompact(const std::filesystem::path& path);
    /**
     * @brief 把网格和已构建的索引存成紧凑文件，供目标板直接加载。
     * @param path 输出路径；若已存在则截断旧文件。
     * @return 数据写入后流状态正常时返回 true。
     */
    bool saveCompact(const std::filesystem::path& path) const;
    /**
     * @brief 查找给定射线上最近的可见三角形。
     * @param origin ENU 起点，m。
     * @param ray ENU 方向，无需归一化；方向的尺度决定深度参数含义。
     * @param max_depth 最大正射线参数；光学轴分量为 1 时表示轴向深度，m。
     * @param hit 成功时输出交点；失败时不要使用其内容。
     * @return 找到最近表面时为 true；参数非法、未命中或超过遍历资源上限时为 false。
     */
    bool raycast(const Eigen::Vector3d& origin, const Eigen::Vector3d& ray, double max_depth, Hit& hit) const;
    /**
     * @brief 返回当前地图保存的三角形数量。
     */
    size_t triangleCount() const {
        return triangles_.size(); // 对原始网格，只计入通过顶点和面积检查的面。
    }
    /**
     * @brief 估算四个内部 vector 的容量占用字节数，不含对象本身及分配器开销。
     */
    size_t storageBytes() const;

private: // 索引布局由紧凑格式和遍历器共同使用。
    /** @brief 32 字节的 AABB 节点；盒子的面平行于 ENU 三个坐标平面。 */
    struct Node {
        Eigen::Vector3f low, high; ///< 盒子在 ENU 每一轴上的最低和最高坐标，m。
        uint32_t first{0}; ///< 叶子为首面编号，内部节点为左孩子编号。
        int32_t second{0}; ///< 正值为叶子面数；负值取反是右孩子编号；0 不是有效节点。
    };
    /** @brief 为索引区间 [begin,end) 建盒子及其子树，返回该盒子的节点编号。 */
    uint32_t build(uint32_t begin, uint32_t end);
    /** @brief 接管已加载并检查过的连续缓冲区，跳过退化剔除、建树与重排。 */
    TerrainMap(std::vector<Triangle> triangles, std::vector<Node> nodes, // 已按叶子排好的网格及节点。
               std::vector<double> parallel_thresholds); // 与三角形逐项对应的阈值。
    std::vector<Triangle> triangles_; ///< ENU 三角网格，m；同一叶子的面连续排列。
    std::vector<double> parallel_thresholds_; ///< 每面 1e-10*|e1|*|e2|，单位 m²；避免求交时重复开方。
    std::vector<uint32_t> order_; ///< 原始网格建树时的临时面索引，重排后释放。
    std::vector<Node> nodes_; ///< BVH 盒子数组，编号 0 是包住全图的根盒子。
};
} // namespace onboard::localization
