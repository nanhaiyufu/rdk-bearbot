# Source after /opt/tros/humble/setup.bash — patched mipi_cam (FOV/cal_alpha fix)
_MIPI_OVERLAY="/home/sunrise/doc/1-camera/third_party/mipi_cam_ws/install/setup.bash"
if [ -f "$_MIPI_OVERLAY" ]; then
  # shellcheck disable=SC1090
  source "$_MIPI_OVERLAY"
fi
unset _MIPI_OVERLAY
