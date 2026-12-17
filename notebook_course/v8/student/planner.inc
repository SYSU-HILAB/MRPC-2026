// 题 3：原 A* 的节点、地图与开放集已经由框架提供。
// MappingNodePtr 是节点指针：用 node->成员 访问，不在本题中新建或释放节点。
// node->index：Eigen::Vector3i(3×1)，栅格整数索引；coord：Vector3d，世界系[m]。
// g_score/f_score：double，代价以栅格步计；Father：MappingNodePtr 父指针。
// id：int，0未发现/1开放/-1关闭；nodeMapIt：该节点在 Openset 中的迭代器。
// getHeu 输入两个有效非空节点，返回有限非负 double 启发值（栅格步）。
double Astarpath::getHeu(MappingNodePtr from, MappingNodePtr to) {
  const Eigen::Vector3d delta = (from->index-to->index).cast<double>().cwiseAbs();
  // 提示：选择与边代价一致、不会高估的距离；可以从欧氏距离开始。
  // ===== 【补全 2A】：补全启发值计算 =====
  return 0.0;
}

// start/goal：世界坐标系下的起点和终点 Vector3d(3×1)[m]；返回 bool 是否找到路径。
// 越界、障碍内或无解返回 false；成功时 terminatePtr 指向回溯终点。
bool Astarpath::AstarSearch(Eigen::Vector3d start, Eigen::Vector3d goal) {
  terminatePtr=nullptr;
  Openset.clear(); resetUsedGrids();
  for (const auto& p : {start,goal}) {
    if(!p.allFinite()||p.x()<gl_xl||p.y()<gl_yl||p.z()<gl_zl||
       p.x()>=gl_xu||p.y()>=gl_yu||p.z()>=gl_zu||isOccupied(coord2gridIndex(p))) return false;
  }
  auto start_index=coord2gridIndex(start);
  goalIdx=coord2gridIndex(goal);
  auto first=Map_Node[start_index.x()][start_index.y()][start_index.z()];
  auto last=Map_Node[goalIdx.x()][goalIdx.y()][goalIdx.z()];
  first->g_score=0;first->f_score=getHeu(first,last);first->Father=nullptr;first->id=1;
  first->nodeMapIt=Openset.insert(std::make_pair(first->f_score,first));
  std::vector<MappingNodePtr> neighbors;
  std::vector<double> edge_costs;
  // neighbors[i] 与 edge_costs[i] 一一对应，后者为从 current 到该邻居的代价。
  while(!Openset.empty()) {
    auto current=Openset.begin()->second;
    Openset.erase(Openset.begin());
    if(current->id==-1)continue;
    current->id=-1;
    if(current->index==goalIdx) {terminatePtr=current;return true;}
    AstarGetSucc(current,neighbors,edge_costs);
    for(size_t i=0;i<neighbors.size();++i) {
      auto neighbor=neighbors[i];
      if(neighbor->id==-1)continue;
      const double candidate_g=current->g_score+edge_costs[i];
      // ===== 【补全 2B】：补全邻居节点更新 =====
      // 首次发现，或找到更小的 g 时，更新父节点、g、f。
      // 提示：id=0 表示未发现，id=1 表示已在开放集。
      // 已在开放集的旧条目应先用 Openset.erase(neighbor->nodeMapIt) 删除。
      // 用 insert(make_pair(f,neighbor)) 返回的迭代器更新 nodeMapIt。
    }
  }
  return false;
}

std::vector<Eigen::Vector3d> Astarpath::getPath() {
  std::vector<Eigen::Vector3d> path;
  // 返回 vector<Vector3d>：按起点→终点排列的世界系路径[m]，包含两端。
  // ===== 【补全 2C】：补全路径回溯 =====
  // 从 terminatePtr 沿 Father 回溯，加入 gridIndex2coord(node->index)，
  // 再 std::reverse(path.begin(),path.end())，使路径从起点到终点。
  // 无解时 terminatePtr=nullptr，返回空路径。
  return path;
}
