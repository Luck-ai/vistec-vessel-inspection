// Return ordered (column, row) pairs in a caller-owned buffer.
#include <nav2_navfn_planner/navfn.hpp>
extern "C" int route(const unsigned char* grid, int w, int h, int sx, int sy,
                     int gx, int gy, float* out, int capacity) {
  if (sx<=0 || sx>=w-1 || sy<=0 || sy>=h-1 ||
      gx<=0 || gx>=w-1 || gy<=0 || gy>=h-1) return 0;
  try {
    nav2_navfn_planner::NavFn planner(w,h);
    int start[] = {sx,sy}, goal[] = {gx,gy};
    planner.setCostmap(grid, true, false);
    planner.setStart(start);
    planner.setGoal(goal);
    if (!planner.calcNavFnAstar([](){return false;})) return 0;
    int n = planner.calcPath(capacity);
    for (int i=0; i<n; ++i) {
      out[2*i] = planner.getPathX()[i];
      out[2*i+1] = planner.getPathY()[i];
    }
    return n;
  } catch (...) {return 0;}
}
