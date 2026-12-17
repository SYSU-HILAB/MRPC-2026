#include "trajectory_guard.h"
#include "Astar_searcher.h"

using namespace std;
using namespace Eigen;

void Astarpath::begin_grid_map(double _resolution, Vector3d global_xyz_l,
                                  Vector3d global_xyz_u, int max_x_id,
                                  int max_y_id, int max_z_id) {
  gl_xl = global_xyz_l(0);
  gl_yl = global_xyz_l(1);
  gl_zl = global_xyz_l(2);

  gl_xu = global_xyz_u(0);
  gl_yu = global_xyz_u(1);
  gl_zu = global_xyz_u(2);

  GRID_X_SIZE = max_x_id;
  GRID_Y_SIZE = max_y_id;
  GRID_Z_SIZE = max_z_id;
  GLYZ_SIZE = GRID_Y_SIZE * GRID_Z_SIZE;
  GLXYZ_SIZE = GRID_X_SIZE * GLYZ_SIZE;

  resolution = _resolution;
  inv_resolution = 1.0 / _resolution;

  data = new uint8_t[GLXYZ_SIZE];
  memset(data, 0, GLXYZ_SIZE * sizeof(uint8_t));

  data_raw = new uint8_t[GLXYZ_SIZE];
  memset(data_raw, 0, GLXYZ_SIZE * sizeof(uint8_t));
  observed_points_.clear();

  Map_Node = new MappingNodePtr **[GRID_X_SIZE];
  for (int i = 0; i < GRID_X_SIZE; i++) {
    Map_Node[i] = new MappingNodePtr *[GRID_Y_SIZE];
    for (int j = 0; j < GRID_Y_SIZE; j++) {
      Map_Node[i][j] = new MappingNodePtr[GRID_Z_SIZE];
      for (int k = 0; k < GRID_Z_SIZE; k++) {
        Vector3i tmpIdx(i, j, k);
        Vector3d pos = gridIndex2coord(tmpIdx);
        Map_Node[i][j][k] = new MappingNode(tmpIdx, pos);
      }
    }
  }
}

void Astarpath::resetGrid(MappingNodePtr ptr) {
  ptr->id = 0;
  ptr->Father = NULL;
  ptr->g_score = inf;
  ptr->f_score = inf;
}

void Astarpath::resetUsedGrids() {
  for (int i = 0; i < GRID_X_SIZE; i++)
    for (int j = 0; j < GRID_Y_SIZE; j++)
      for (int k = 0; k < GRID_Z_SIZE; k++)
        resetGrid(Map_Node[i][j][k]);
}

void Astarpath::set_barrier(const double coord_x, const double coord_y,
                             const double coord_z) {
  if (coord_x < gl_xl || coord_y < gl_yl || coord_z < gl_zl ||
      coord_x >= gl_xu || coord_y >= gl_yu || coord_z >= gl_zu)
    return;
  if (!observed_points_.emplace(coord_x,coord_y,coord_z).second) return;

  int idx_x = static_cast<int>((coord_x - gl_xl) * inv_resolution);
  int idx_y = static_cast<int>((coord_y - gl_yl) * inv_resolution);
  int idx_z = static_cast<int>((coord_z - gl_zl) * inv_resolution);

  const int raw_index = idx_x * GLYZ_SIZE + idx_y * GRID_Z_SIZE + idx_z;
  data_raw[raw_index] = 1;
  // 0.322 m arm+prop radius, 0.087 m map half-voxel and a small tracking margin.
  // Measure from the actual point: snapping obstacles before inflating can
  // incorrectly occupy an otherwise clear start cell near a grid boundary.
  const double radius = 0.45 + std::sqrt(3.0) * resolution / 2.0;
  const int cells = static_cast<int>(std::ceil(radius / resolution));
  for (int x = std::max(0,idx_x-cells); x <= std::min(GRID_X_SIZE-1,idx_x+cells); ++x)
    for (int y = std::max(0,idx_y-cells); y <= std::min(GRID_Y_SIZE-1,idx_y+cells); ++y)
      for (int z = std::max(0,idx_z-cells); z <= std::min(GRID_Z_SIZE-1,idx_z+cells); ++z)
        if (std::pow(gl_xl+(x+.5)*resolution-coord_x,2) +
            std::pow(gl_yl+(y+.5)*resolution-coord_y,2) +
            std::pow(gl_zl+(z+.5)*resolution-coord_z,2) <= radius*radius)
          data[x*GLYZ_SIZE+y*GRID_Z_SIZE+z] = 1;
}

vector<Vector3d> Astarpath::getVisitedNodes() {
  vector<Vector3d> visited_nodes;
  for (int i = 0; i < GRID_X_SIZE; i++)
    for (int j = 0; j < GRID_Y_SIZE; j++)
      for (int k = 0; k < GRID_Z_SIZE; k++) {
        // if(Map_Node[i][j][k]->id != 0) // visualize all nodes in open and
        // close list
        if (Map_Node[i][j][k]->id ==
            -1) // visualize nodes in close list only
          visited_nodes.push_back(Map_Node[i][j][k]->coord);
      }

  ROS_WARN("visited_nodes size : %zu", visited_nodes.size());
  return visited_nodes;
}

Vector3d Astarpath::gridIndex2coord(const Vector3i &index) {
  Vector3d pt;

  pt(0) = ((double)index(0) + 0.5) * resolution + gl_xl;
  pt(1) = ((double)index(1) + 0.5) * resolution + gl_yl;
  pt(2) = ((double)index(2) + 0.5) * resolution + gl_zl;

  return pt;
}

Vector3i Astarpath::coord2gridIndex(const Vector3d &pt) {
  Vector3i idx;
  idx << min(max(int((pt(0) - gl_xl) * inv_resolution), 0), GRID_X_SIZE - 1),
      min(max(int((pt(1) - gl_yl) * inv_resolution), 0), GRID_Y_SIZE - 1),
      min(max(int((pt(2) - gl_zl) * inv_resolution), 0), GRID_Z_SIZE - 1);

  return idx;
}

Vector3i Astarpath::c2i(const Vector3d &pt) {
  Vector3i idx;
  idx << min(max(int((pt(0) - gl_xl) * inv_resolution), 0), GRID_X_SIZE - 1),
      min(max(int((pt(1) - gl_yl) * inv_resolution), 0), GRID_Y_SIZE - 1),
      min(max(int((pt(2) - gl_zl) * inv_resolution), 0), GRID_Z_SIZE - 1);

  return idx;
}

Eigen::Vector3d Astarpath::coordRounding(const Eigen::Vector3d &coord) {
  return gridIndex2coord(coord2gridIndex(coord));
}

inline bool Astarpath::isOccupied(const Eigen::Vector3i &index) const {
  return isOccupied(index(0), index(1), index(2));
}

bool Astarpath::is_occupy(const Eigen::Vector3i &index) {
  return isOccupied(index(0), index(1), index(2));
}

bool Astarpath::is_occupy_raw(const Eigen::Vector3i &index) {
  int idx_x = index(0);
  int idx_y = index(1);
  int idx_z = index(2);
  return (idx_x >= 0 && idx_x < GRID_X_SIZE && idx_y >= 0 && idx_y < GRID_Y_SIZE &&
          idx_z >= 0 && idx_z < GRID_Z_SIZE &&
          (data_raw[idx_x * GLYZ_SIZE + idx_y * GRID_Z_SIZE + idx_z] == 1));
}

inline bool Astarpath::isFree(const Eigen::Vector3i &index) const {
  return isFree(index(0), index(1), index(2));
}

inline bool Astarpath::isOccupied(const int &idx_x, const int &idx_y,
                                        const int &idx_z) const {
  return (idx_x >= 0 && idx_x < GRID_X_SIZE && idx_y >= 0 && idx_y < GRID_Y_SIZE &&
          idx_z >= 0 && idx_z < GRID_Z_SIZE &&
          ((gl_zl+(idx_z+.5)*resolution)<0.4 ||
           data[idx_x * GLYZ_SIZE + idx_y * GRID_Z_SIZE + idx_z] == 1));
}

inline bool Astarpath::isFree(const int &idx_x, const int &idx_y,
                                    const int &idx_z) const {
  return (idx_x >= 0 && idx_x < GRID_X_SIZE && idx_y >= 0 && idx_y < GRID_Y_SIZE &&
          idx_z >= 0 && idx_z < GRID_Z_SIZE &&
          (gl_zl+(idx_z+.5)*resolution)>=0.4 &&
          (data[idx_x * GLYZ_SIZE + idx_y * GRID_Z_SIZE + idx_z] < 1));
}

void Astarpath::AstarGetSucc(MappingNodePtr currentPtr,
                                          vector<MappingNodePtr> &neighborPtrSets,
                                          vector<double> &edgeCostSets) {
  neighborPtrSets.clear();
  edgeCostSets.clear();
  Vector3i Idx_neighbor;
  for (int dx = -1; dx < 2; dx++) {
    for (int dy = -1; dy < 2; dy++) {
      for (int dz = -1; dz < 2; dz++) {

        if (dx == 0 && dy == 0 && dz == 0)
          continue;

        Idx_neighbor(0) = (currentPtr->index)(0) + dx;
        Idx_neighbor(1) = (currentPtr->index)(1) + dy;
        Idx_neighbor(2) = (currentPtr->index)(2) + dz;

        if (Idx_neighbor(0) < 0 || Idx_neighbor(0) >= GRID_X_SIZE ||
            Idx_neighbor(1) < 0 || Idx_neighbor(1) >= GRID_Y_SIZE ||
            Idx_neighbor(2) < 0 || Idx_neighbor(2) >= GRID_Z_SIZE) {
          continue;
        }

        // A diagonal must not cut an occupied voxel's edge or corner. Every
        // touched intermediate cell belongs to the same conservative graph.
        bool clear = true;
        for (int mask = 1; mask < 8 && clear; ++mask) {
          const Vector3i touched = currentPtr->index + Vector3i(
              (mask & 1) ? dx : 0, (mask & 2) ? dy : 0, (mask & 4) ? dz : 0);
          if (!isFree(touched)) clear = false;
        }
        if (!clear) continue;

        neighborPtrSets.push_back(
            Map_Node[Idx_neighbor(0)][Idx_neighbor(1)][Idx_neighbor(2)]);
        edgeCostSets.push_back(sqrt(dx * dx + dy * dy + dz * dz));
      }
    }
  }
}

bool Astarpath::segmentFree(const Vector3d& start, const Vector3d& end) const {
  if (!start.allFinite() || !end.allFinite()) return false;
  const Vector3d lower(gl_xl, gl_yl, gl_zl);
  const Vector3d upper(gl_xu, gl_yu, gl_zu);
  if ((start.array()<lower.array()).any() || (end.array()<lower.array()).any() ||
      (start.array()>=upper.array()).any() || (end.array()>=upper.array()).any()) return false;
  const Vector3d a = (start-lower)*inv_resolution;
  const Vector3d b = (end-lower)*inv_resolution;
  const Vector3d delta = b-a;
  std::vector<double> cuts{0.0,1.0};
  for (int axis=0; axis<3; ++axis) {
    if (std::abs(delta[axis])<1e-12) continue;
    const int first = static_cast<int>(std::ceil(std::min(a[axis],b[axis])));
    const int last = static_cast<int>(std::floor(std::max(a[axis],b[axis])));
    for (int plane=first; plane<=last; ++plane) {
      const double t = (plane-a[axis])/delta[axis];
      if (t>0.0 && t<1.0) cuts.push_back(t);
    }
  }
  std::sort(cuts.begin(),cuts.end());
  auto clear_at = [&](double t) {
    const Vector3d p = a+t*delta;
    Vector3i low,high;
    for (int axis=0; axis<3; ++axis) {
      const double plane=std::round(p[axis]);
      if (std::abs(p[axis]-plane)<1e-9) {
        low[axis]=static_cast<int>(plane)-1; high[axis]=static_cast<int>(plane);
      } else low[axis]=high[axis]=static_cast<int>(std::floor(p[axis]));
    }
    for(int x=low.x();x<=high.x();++x)
      for(int y=low.y();y<=high.y();++y)
        for(int z=low.z();z<=high.z();++z)
          if(!isFree(x,y,z))return false;
    return true;
  };
  // Check every boundary intersection and each open interval between them.
  // This also handles paths lying along a voxel face, unlike fixed sampling.
  for(size_t i=0;i<cuts.size();++i) {
    if(!clear_at(cuts[i]))return false;
    if(i && !clear_at((cuts[i-1]+cuts[i])*.5))return false;
  }
  return true;
}

// 学生题：只补全以下三个接口。详细契约见中文作业界面第三节。
// 占位实现明确失败，避免未初始化变量或空循环被误当作控制故障。
double Astarpath::getHeu(MappingNodePtr node1, MappingNodePtr node2) {
  // TODO Q3.1 / STEP 1.1：与 26 邻域边代价一致的启发函数。
  return 0.0;  // 安全占位值；不代表已完成启发函数题。
}

bool Astarpath::AstarSearch(Vector3d start_pt, Vector3d end_pt) {
  // TODO Q3.1 / STEP 1.2：初始化、边界检查、搜索及候选更新。
  terminatePtr = nullptr;
  ROS_WARN_ONCE("STUDENT_TODO: complete the three A* interfaces before flight");
  return false;
}

vector<Vector3d> Astarpath::getPath() {
  // TODO Q3.1 / STEP 1.3：成功时恢复含两端的路径；失败时为空。
  return {};
}


std::vector<Vector3d> Astarpath::pathSimplify(const vector<Vector3d> &path,
                                               double path_resolution) {

  if (path.size() <= 2) return path;

  //init
  double dmax=0,d;
  int index=0;
  int end = path.size();
  //1.计算距离首尾连成直线最大的点，并将点集从此处分开
  for(int i=1;i<end-1;i++)
  {
    d=perpendicularDistance(path[i],path[0],path[end-1]);
    if(d>dmax)
    {
      index=i;
      dmax=d;
    }
  }
  const bool shortcut_safe = segmentFree(path.front(),path.back());
  if (!shortcut_safe && index == 0) index = end/2;
  vector<Vector3d> subPath1;
  int j = 0;
  while(j<index+1){
    subPath1.push_back(path[j]);
    j++;
  }
  vector<Vector3d> subPath2;
  j = index; // both recursive subpaths must retain their shared split point
   while(j<int(path.size())){
    subPath2.push_back(path[j]);
    j++;
  }
  //2.拆分点集
  vector<Vector3d> recPath1;
  vector<Vector3d> recPath2;
  vector<Vector3d> resultPath;
  if(dmax>path_resolution || !shortcut_safe)
  {
    recPath1=pathSimplify(subPath1,path_resolution);
    recPath2=pathSimplify(subPath2,path_resolution);
   for(int i=0;i<int(recPath1.size());i++){
    resultPath.push_back(recPath1[i]);
  }
     for(int i=1;i<int(recPath2.size());i++){
    resultPath.push_back(recPath2[i]);
  }
  }else{
    if(path.size()>1){
      resultPath.push_back(path[0]);
      resultPath.push_back(path[end-1]);
    }else{
      resultPath.push_back(path[0]);
    }
    
  }

  return resultPath;
}

double Astarpath::perpendicularDistance(const Eigen::Vector3d point_insert,const Eigen:: Vector3d point_st,const Eigen::Vector3d point_end)
{
  Vector3d line1=point_end-point_st;
  Vector3d line2=point_insert-point_st;
  if (line1.norm() < 1e-9) return line2.norm();
  return double(line2.cross(line1).norm()/line1.norm());
}

Vector3d Astarpath::getPosPoly(MatrixXd polyCoeff, int k, double t) {
  Vector3d ret;
  int _poly_num1D = (int)polyCoeff.cols() / 3;
  for (int dim = 0; dim < 3; dim++) {
    VectorXd coeff = (polyCoeff.row(k)).segment(dim * _poly_num1D, _poly_num1D);
    VectorXd time = VectorXd::Zero(_poly_num1D);

    for (int j = 0; j < _poly_num1D; j++)
      if (j == 0)
        time(j) = 1.0;
      else
        time(j) = pow(t, j);

    ret(dim) = coeff.dot(time);
    // cout << "dim:" << dim << " coeff:" << coeff << endl;
  }

  return ret;
}


int Astarpath::safeCheck(MatrixXd polyCoeff, VectorXd time, double start_time) {
  if (polyCoeff.cols()!=18 || polyCoeff.rows()!=time.size() || !polyCoeff.allFinite()) return 0;
  auto free_box = [&](const Vector3d& low, const Vector3d& high) {
    if (low.x()<gl_xl || high.x()>=gl_xu || low.y()<gl_yl || high.y()>=gl_yu ||
        low.z()<0.4 || high.z()>=gl_zu) return false;
    const Vector3d lower(gl_xl,gl_yl,gl_zl);
    Vector3i first=((low-lower)*inv_resolution-Vector3d::Constant(1e-9)).array().floor().cast<int>();
    Vector3i last=((high-lower)*inv_resolution+Vector3d::Constant(1e-9)).array().floor().cast<int>();
    for (int x=first.x(); x<=last.x(); ++x)
      for (int y=first.y(); y<=last.y(); ++y)
        for (int z=first.z(); z<=last.z(); ++z)
          if (isOccupied(Vector3i(x,y,z))) return false;
    return true;
  };
  for (int i=0;i<polyCoeff.rows();++i) {
    if (!std::isfinite(time(i)) || time(i)<=0) return i;
    if (start_time>=time(i)) { start_time-=time(i); continue; }
    auto curve=mrpc_guard::bernstein(polyCoeff.row(i),time(i));
    if (start_time>0) {
      mrpc_guard::Curve ignored,remaining;
      mrpc_guard::split(curve,start_time/time(i),ignored,remaining); curve=remaining;
    }
    start_time=0;
    if (!mrpc_guard::corridorFree(curve,free_box)) return i;
  }
  return -1;
}

void Astarpath::resetOccupy(){
  observed_points_.clear();
  for (int i = 0; i < GRID_X_SIZE; i++)
for (int j = 0; j < GRID_Y_SIZE; j++)
  for (int k = 0; k < GRID_Z_SIZE; k++) {
    data[i * GLYZ_SIZE + j * GRID_Z_SIZE + k] = 0;
    data_raw[i * GLYZ_SIZE + j * GRID_Z_SIZE + k] = 0;
  }
}
