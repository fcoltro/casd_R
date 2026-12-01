/*
 * Aether Kernel v0.1 — Pure-Rust Geometric Kernel C / Scripting Bridge Header
 *
 * Companion C declaration for driving `AetherSession` via opaque handles or the
 * zero-dependency JSON-RPC command protocol (`AetherSession::execute_json`).
 *
 * Dual-licensed under MIT OR Apache-2.0.
 */

#ifndef AETHER_KERNEL_H
#define AETHER_KERNEL_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct AetherSession AetherSession;
typedef uint64_t AetherSurfaceHandle;
typedef uint64_t AetherSolidHandle;

typedef struct AetherSeamMetrics {
    double max_position_gap;
    double max_normal_angle_deg;
    double max_curvature_diff;
    double max_curvature_rate_diff;
    int32_t satisfies_g3;
} AetherSeamMetrics;

typedef struct AetherManifoldMetrics {
    uint64_t vertex_count;
    uint64_t edge_count;
    uint64_t face_count;
    int64_t euler_characteristic;
    uint64_t unmatched_half_edges;
    int32_t is_closed_manifold;
} AetherManifoldMetrics;

/*
 * Standard JSON-RPC command verbs supported by `AetherSession::execute_json`:
 *   - {"op":"create_box","min":[x0,y0,z0],"max":[x1,y1,z1]}
 *   - {"op":"boolean_diff","a":1,"b":2}
 *   - {"op":"validate_solid","solid":3}
 *   - {"op":"export_solid_step","solid":3,"name":"part"}
 *   - {"op":"create_fender_pair"}
 *   - {"op":"align_g3","primary":1,"secondary":2}
 *   - {"op":"measure_seam","a":1,"b":3}
 *   - {"op":"stats"}
 */

#ifdef __cplusplus
}
#endif

#endif /* AETHER_KERNEL_H */
