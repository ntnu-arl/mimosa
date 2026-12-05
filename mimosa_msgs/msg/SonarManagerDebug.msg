Header header

bool initialized

# timings [ms], one per step of the callback
float32 t_full
float32 t_preprocess        # PointCloud2 -> lidar::Point + filters
float32 t_declare           # graph_manager_->declare
float32 t_geometric         # geometric_->preprocess + getFactors
float32 t_define            # graph_manager_->define
float32 t_update_map        # geometric_->updateMap
float32 t_publish_results

# point counts per ping
int32 n_points_in
int32 n_points_out_of_range   # outside range_min/max (incl. NaN)
int32 n_points_excluded       # inside the excluded range window
int32 n_points_low_intensity
int32 n_points_surface        # at or above (water surface - surface_margin), from the pressure depth
int32 n_points_ghost          # beyond their coarse cell's near range + ghost_margin (ghost filter)
int32 n_points_valid          # passed to lidar::Geometric

float32 sonar_depth           # m, from the pressure (NaN if the surface filter is off or had no pressure)
