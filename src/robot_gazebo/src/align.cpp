// Project the four half-pixel corners of each depth sample into the colour
// pinhole. Keep the nearest colour-axis Z per covered pixel. Holes stay NaN.
#include <algorithm>
#include <cmath>
#include <limits>

extern "C" void register_depth(const float* depth, int w, int h, float* out, int ow, int oh,
                               const double* kd, const double* kc, const double* t) {
  std::fill(out, out+ow*oh, std::numeric_limits<float>::quiet_NaN());
  for (int y=0; y<h; ++y) for (int x=0; x<w; ++x) {
    const double z = depth[y*w+x];
    if (!(z>0) || !std::isfinite(z)) continue;
    const double dx=z/kd[0], dy=z/kd[4];
    const double a=(x-kd[2])*dx, b=(y-kd[5])*dy;
    const double X=t[0]*a+t[1]*b+t[2]*z+t[3];
    const double Y=t[4]*a+t[5]*b+t[6]*z+t[7];
    const double Z=t[8]*a+t[9]*b+t[10]*z+t[11];
    if (Z<=0) continue;
    double left=ow, right=-1, top=oh, bottom=-1;
    for (double i : {-.5,.5}) for (double j : {-.5,.5}) {
      const double d=Z+t[8]*i*dx+t[9]*j*dy;
      if (d<=0) continue;
      const double u=kc[0]*(X+t[0]*i*dx+t[1]*j*dy)/d+kc[2];
      const double v=kc[4]*(Y+t[4]*i*dx+t[5]*j*dy)/d+kc[5];
      left=std::min(u,left); right=std::max(u,right);
      top=std::min(v,top); bottom=std::max(v,bottom);
    }
    for (int v=std::ceil(std::max(0.,top)); v<oh && v<=bottom; ++v)
      for (int u=std::ceil(std::max(0.,left)); u<ow && u<=right; ++u) {
        auto &p=out[v*ow+u];
        if (!std::isfinite(p) || Z<p) p=Z;
      }
  }
}
