use tb4_core::{DistanceField, Grid};

/// m from an obstacle that is lethal in the global costmap: the robot's centre does not fit
pub const GLOBAL_LETHAL_M: f64 = 0.2;
/// m past that over which the cost falls to 0
pub const GLOBAL_INFLATE_M: f64 = 0.5;

/// team7 global costmap (/global_costmap/costmap): 100 within GLOBAL_LETHAL_M of an obstacle, 100..60 over
/// GLOBAL_INFLATE_M past it, 0 beyond, -1 where `map` is unknown. `df` is the obstacle distance field on `map`'s grid
pub fn global_cost(map: &Grid, df: &DistanceField) -> Grid {
    let data = df
        .dist
        .iter()
        .enumerate()
        .map(|(k, &d)| {
            if map.data[k] < 0 {
                return -1;
            }
            let d = d as f64;
            // the band sits in the upper part of 0..100 so the RViz palette draws it clearly; free space stays 0
            if d <= GLOBAL_LETHAL_M {
                100
            } else if d <= GLOBAL_LETHAL_M + GLOBAL_INFLATE_M {
                (60.0 + 40.0 * (1.0 - (d - GLOBAL_LETHAL_M) / GLOBAL_INFLATE_M)).round() as i8
            } else {
                0
            }
        })
        .collect();
    Grid { meta: df.meta, data }
}
