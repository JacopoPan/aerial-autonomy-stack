# shellcheck shell=bash
# Where the drones spawn, in one place:
# - create_*_drones_and_world.sh use spawn_xy to place them
# - start_here/sim_run.sh uses spawn_lla for their START_LLA

# Usage: spawn_xy AUTOPILOT quad|vtol|tail N, prints "x y" (in m, x is east, y is north) of the Nth drone of that type
spawn_xy() {
  local first_y=0
  case "$1 $2" in
    "px4 vtol") first_y=2 ;;
    "px4 tail") first_y=4 ;;
    "ardupilot vtol") first_y=3 ;;
    "ardupilot tail") first_y=6 ;;
  esac
  echo "$((2 * ($3 - 1))) $((2 * ($3 - 1) + first_y))"
}

# Usage: spawn_lla AUTOPILOT quad|vtol|tail N WORLD, prints the same point as "latitude,longitude,altitude"
spawn_lla() {
  local sdf lat lon alt # The world's file and the coordinates of its origin
  sdf="$(dirname "${BASH_SOURCE[0]}")/../simulation_worlds/$4.sdf"
  lat=$(grep -oP '(?<=<latitude_deg>)[^<]+' "$sdf")
  lon=$(grep -oP '(?<=<longitude_deg>)[^<]+' "$sdf")
  alt=$(grep -oP '(?<=<elevation>)[^<]+' "$sdf")
  spawn_xy "$1" "$2" "$3" | awk -v lat="$lat" -v lon="$lon" -v alt="$alt" '{ # $1 is x, $2 is y; 1 degree is 111320m (of longitude, times the cosine of the latitude)
    printf "%.7f,%.7f,%.1f", lat + $2 / 111320, lon + $1 / (111320 * cos(lat * 3.14159 / 180)), alt
  }'
}
