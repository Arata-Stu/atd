#pragma once

#include <cmath>

namespace atd_vo::pnp
{
// 観測座標は cuVSLAM の正規化平面。情報行列は対称な 2×2。
struct Observation
{
  float x, y, z, u, v, uu, uv, vv;
  int camera;
};

struct Camera
{
  double m[3][4];  // camera_from_base
};

struct Scene
{
  Camera cameras[2];
  double huber, min_depth;
};

// base_from_world。左摂動で [ωz, vx, vy] を現在の車体座標で解く。
struct Pose
{
  double c, s, tx, ty;
};

struct Normal
{
  // H00, H01, H02, H11, H12, H22, gradient[3], cost, valid count
  double values[11];
  void add(const Normal & other)
  {
    for (int i = 0; i < 11; ++i) {values[i] += other.values[i];}
  }
};

#ifdef __CUDACC__
__host__ __device__
#endif
inline Normal contribution(const Observation & o, const Scene & scene, Pose p)
{
  const double x = p.c * o.x - p.s * o.y + p.tx;
  const double y = p.s * o.x + p.c * o.y + p.ty;
  const auto & m = scene.cameras[o.camera].m;
  double q[3];
  for (int i = 0; i < 3; ++i) {
    q[i] = m[i][0] * x + m[i][1] * y + m[i][2] * o.z + m[i][3];
  }
  if (!(q[2] > scene.min_depth)) {return {};}
  const double iz = 1. / q[2];
  const double u = q[0] * iz, v = q[1] * iz;
  const double du = u - o.u, dv = v - o.v;
  const double a = o.uu * du + o.uv * dv, b = o.uv * du + o.vv * dv;
  const double e2 = du * a + dv * b;
  const double delta = scene.huber;
  const bool robust = delta > 0. && e2 > delta * delta;
  const double weight = robust ? delta / sqrt(e2) : 1.;
  const double cost = robust ? delta * (sqrt(e2) - .5 * delta) : .5 * e2;

  // dπ / d(x,y) と d(x,y) / d(ωz, vx, vy) の積。z は点ごとに異なる。
  const double ux = (m[0][0] - u * m[2][0]) * iz;
  const double uy = (m[0][1] - u * m[2][1]) * iz;
  const double vx = (m[1][0] - v * m[2][0]) * iz;
  const double vy = (m[1][1] - v * m[2][1]) * iz;
  const double ju[] = {-y * ux + x * uy, ux, uy};
  const double jv[] = {-y * vx + x * vy, vx, vy};
  Normal n{};
  int idx = 0;
  for (int i = 0; i < 3; ++i) {
    const double wu = weight * (o.uu * ju[i] + o.uv * jv[i]);
    const double wv = weight * (o.uv * ju[i] + o.vv * jv[i]);
    for (int j = i; j < 3; ++j) {
      n.values[idx++] = wu * ju[j] + wv * jv[j];
    }
    n.values[6 + i] = wu * du + wv * dv;
  }
  n.values[9] = cost;
  n.values[10] = 1.;
  return n;
}

class CudaNormal
{
public:
  CudaNormal();
  ~CudaNormal();
  CudaNormal(const CudaNormal &) = delete;
  CudaNormal & operator=(const CudaNormal &) = delete;
  void upload(const Observation * observations, int count);
  Normal evaluate(const Scene & scene, Pose pose) const;

private:
  struct Buffers;
  Buffers * buffers_;
};
}  // namespace atd_vo::pnp
