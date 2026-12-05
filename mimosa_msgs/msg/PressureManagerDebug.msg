Header header

float32 depth                 # m, pressure / (water_density * gravity) (absolute, incl. the air pressure)
float32 depth_change          # m, depth - depth at the anchor
float32 z_target              # m, map height (z up) the factor pulls the sensor to
int32 declaration_result      # graph::Manager::DeclarationResult (as int)
