/* Baseline: Censi's PL-ICP (csm sm_icp, point-to-line) run scan-to-previous-scan on the same
 * scan file as rf2o_offline, with the parameter defaults of the ROS laser_scan_matcher package.
 * Writes "t x y th ms" per scan. (Replication harness, not upstream code.) */
#include <csm/csm_all.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>

static double now_ms(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6; }

static LDP read_scan(FILE* f, double* t) {
  double rx, ry, rth, fov, rmax; int n, c;
  while ((c = fgetc(f)) == '#' || c == '\n') { if (c == '#') while ((c = fgetc(f)) != '\n' && c != EOF); }
  if (c == EOF) return NULL;
  ungetc(c, f);
  if (fscanf(f, "%lf %lf %lf %lf %d %lf %lf", t, &rx, &ry, &rth, &n, &fov, &rmax) != 7) return NULL;
  LDP ld = ld_alloc_new(n);
  ld->min_theta = -fov / 2; ld->max_theta = fov / 2;
  for (int i = 0; i < n; i++) {
    double r; if (fscanf(f, "%lf", &r) != 1) { ld_free(ld); return NULL; }
    ld->theta[i] = -fov / 2 + i * fov / (n - 1);
    ld->cluster[i] = -1;
    if (r > 0.01 && r < rmax) { ld->valid[i] = 1; ld->readings[i] = r; }
    else { ld->valid[i] = 0; ld->readings[i] = -1; }
  }
  for (int k = 0; k < 3; k++) { ld->odometry[k] = 0; ld->estimate[k] = 0; ld->true_pose[k] = 0; }
  return ld;
}

int main(int argc, char** argv) {
  if (argc < 3) { fprintf(stderr, "usage: csm_offline scans.txt out.txt\n"); return 2; }
  FILE* f = fopen(argv[1], "r"); FILE* o = fopen(argv[2], "w");
  sm_debug_write(0);
  struct sm_params p; memset(&p, 0, sizeof(p));
  /* laser_scan_matcher defaults */
  p.max_angular_correction_deg = 45.0; p.max_linear_correction = 0.50; p.max_iterations = 10;
  p.epsilon_xy = 1e-6; p.epsilon_theta = 1e-6; p.max_correspondence_dist = 0.3; p.sigma = 0.010;
  p.use_corr_tricks = 1; p.restart = 0; p.restart_threshold_mean_error = 0.01; p.restart_dt = 1.0;
  p.restart_dtheta = 0.1; p.clustering_threshold = 0.25; p.orientation_neighbourhood = 20;
  p.use_point_to_line_distance = 1; p.do_alpha_test = 0; p.do_alpha_test_thresholdDeg = 20.0;
  p.outliers_maxPerc = 0.90; p.outliers_adaptive_order = 0.7; p.outliers_adaptive_mult = 2.0;
  p.do_visibility_test = 0; p.outliers_remove_doubles = 1; p.do_compute_covariance = 0;
  p.debug_verify_tricks = 0; p.use_ml_weights = 0; p.use_sigma_weights = 0;
  p.min_reading = 0.0; p.max_reading = 1e3;
  double X = 0, Y = 0, TH = 0, t, total = 0; int k = 0, fails = 0;
  LDP ref = read_scan(f, &t);
  fprintf(o, "%.9f 0 0 0 0\n", t); k = 1;
  LDP sens;
  while ((sens = read_scan(f, &t)) != NULL) {
    struct sm_result r; memset(&r, 0, sizeof(r));
    p.laser_ref = ref; p.laser_sens = sens;
    p.first_guess[0] = p.first_guess[1] = p.first_guess[2] = 0;
    double t0 = now_ms();
    sm_icp(&p, &r);
    double ms = now_ms() - t0; total += ms;
    if (r.valid) { /* compose increment (expressed in the previous laser frame) */
      double c = cos(TH), s = sin(TH);
      X += c * r.x[0] - s * r.x[1]; Y += s * r.x[0] + c * r.x[1]; TH = atan2(sin(TH + r.x[2]), cos(TH + r.x[2]));
    } else fails++;
    fprintf(o, "%.9f %.9f %.9f %.9f %.6f\n", t, X, Y, TH, ms);
    ld_free(ref); ref = sens; k++;
  }
  ld_free(ref);
  fprintf(stderr, "[csm_offline] scans=%d failed=%d mean_ms=%.4f\n", k, fails, k > 1 ? total / (k - 1) : 0);
  fclose(o); fclose(f);
  return 0;
}
