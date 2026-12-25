#!/usr/bin/env bash
# 只管理本次 Quest 连接和遥操作进程。默认通过局域网 HTTPS 直连。
set -eo pipefail

keep_awake=1
transport=lan
ros_control=0
grippers=0
while (( $# )); do
  case $1 in
    --allow-sleep) keep_awake=0 ;;
    --keep-awake) keep_awake=1 ;;
    --usb) transport=usb ;;
    --lan) transport=lan ;;
    --ros2-control) ros_control=1 ;;
    --ros2-grippers) ros_control=1; grippers=1 ;;
    --wifi) transport=wifi ;;
    --setup-wifi) transport=setup ;;
    *) echo "用法：$0 [--ros2-control | --ros2-grippers] [--lan | --wifi | --usb | --setup-wifi] [--allow-sleep | --keep-awake]" >&2; exit 2 ;;
  esac
  shift
done

if [[ -v VR_TELEOP_REAL || -v VR_TELEOP_ARM || -v VR_TELEOP_GRIPPERS || -v VR_TELEOP_LOCAL ]]; then
  clock_ok=0
  if [[ -v VR_TELEOP_LOCAL ]]; then
    if [[ $VR_TELEOP_LOCAL == 1 && ${ROS_LOCALHOST_ONLY:-} == 1 && ! -v VR_TELEOP_TIME_FILE &&
          ! -v VR_TELEOP_TIME_OFFSET_NS && ! -v VR_TELEOP_TIME_EPOCH_NS &&
          ! -v VR_TELEOP_TIME_DRIFT_PPB && ! -v VR_TELEOP_TIME_LIMIT_S ]]; then clock_ok=1; fi
  elif [[ ${VR_TELEOP_TIME_FILE:-} == /* ]]; then clock_ok=1; fi
  if [[ ${VR_TELEOP_REAL:-} != 1 || ! ${VR_TELEOP_ARM:-} =~ ^(left|right|both)$ ||
        ${VR_TELEOP_POSE:-} != 1 || $clock_ok != 1 ||
        $ros_control != 1 || $transport != lan ||
        ( $grippers == 1 && ( ${VR_TELEOP_GRIPPERS:-} != 1 || ${VR_TELEOP_ARM:-} != both ) ) ||
        ( $grippers == 0 && -v VR_TELEOP_GRIPPERS ) ]]; then
    echo "真机遥操作需要显式选臂、有效的本机或跨机时钟、VR_TELEOP_POSE=1 以及 --lan，夹爪需要双臂会话单独授权。" >&2
    exit 2
  fi
fi

# 直接运行安装脚本时，以脚本旁边的节点为准。兼容 colcon 的独立和合并安装。
# setup.bash 会读取未设置的可选变量，加载完成后再启用 nounset。
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
if [[ ! -x "$script_dir/modi_vr_teleop_node" ]]; then
  # 从源码启动时在本机架构的工作区与包内安装中选择较新的节点。
  arch=$(uname -m)
  if [[ "$arch" == aarch64 ]]; then arch=arm64-cross; fi
  workspace="$script_dir/../../install/$arch"
  local_install="$script_dir/../install"
  for prefix in "$workspace/modi_vr_teleop" "$workspace" "$local_install/modi_vr_teleop" "$local_install"; do
    candidate="$prefix/lib/modi_vr_teleop"
    if [[ -x "$candidate/modi_vr_teleop_node" && "$candidate/modi_vr_teleop_node" -nt "$script_dir/modi_vr_teleop_node" ]]; then
      script_dir=$(cd -- "$candidate" && pwd -P)
    fi
  done
fi
if [[ -x "$script_dir/modi_vr_teleop_node" ]]; then
  teleop_prefix=$(cd -- "$script_dir/../.." && pwd -P)
  if [[ -r "$teleop_prefix/setup.bash" ]]; then
    source "$teleop_prefix/setup.bash"
  elif [[ -r "$teleop_prefix/../setup.bash" ]]; then
    source "$teleop_prefix/../setup.bash"
  fi
elif ! teleop_prefix=$(ros2 pkg prefix modi_vr_teleop 2>/dev/null); then
  echo "找不到 modi_vr_teleop，请先加载工作区的 setup.bash 或直接运行安装目录中的脚本" >&2
  exit 1
fi
set -u
node="$teleop_prefix/lib/modi_vr_teleop/modi_vr_teleop_node"
config="$teleop_prefix/share/modi_vr_teleop/config/vr_teleop.yaml"
[[ -x $node && -r $config ]] || { echo "遥操作节点或配置缺失，请检查 $teleop_prefix" >&2; exit 1; }
# 让节点的 ament 索引与脚本选中的安装目录一致。
export AMENT_PREFIX_PATH="$teleop_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
printf '遥操节点 %s\n参数文件 %s\n' "$node" "$config"

command -v curl >/dev/null || { echo "请安装 curl" >&2; exit 1; }
state_dir="${XDG_STATE_HOME:-$HOME/.local/state}/modi_vr_teleop"
mkdir -p "$state_dir"
wifi_file="$state_dir/quest_wifi"
expected_serial=
endpoint=

# USB 和 Wi-Fi 可以同时出现在 adb devices 中。所有设备操作都固定到所选连接。
quest_property() {
  timeout 5s "$adb_bin" -s "$1" shell getprop "$2" | tr -d "\r"
}

# 部分系统不向 shell 公开 TLS 端口。仅匹配当前头显的无线调试服务。
quest_tls_address() {
  timeout 3s "$adb_bin" mdns services 2>/dev/null |
    awk -v sn="$1" -v ip="$2" '
      $2 ~ /^_adb-tls-connect[.]_tcp[.]?$/ && index($1, "adb-" sn "-") == 1 &&
      (ip == "" || index($3, ip ":") == 1) {print $3; exit}' || true
}

if [[ $transport != lan ]]; then
  adb_bin=${ADB_BIN:-adb}
  if ! command -v "$adb_bin" >/dev/null && [[ -z ${ADB_BIN:-} ]]; then
    for candidate in "$HOME/Android/Sdk/platform-tools/adb" "$HOME/miniforge3/envs/vr-teleop/bin/adb"; do
      if [[ -x $candidate ]]; then adb_bin=$candidate; break; fi
    done
  fi
  command -v "$adb_bin" >/dev/null || { echo "请安装 ADB 或设置 ADB_BIN" >&2; exit 1; }
fi

if [[ $transport == usb || $transport == setup ]]; then
  usb=${ANDROID_SERIAL:-$("$adb_bin" -d get-serialno 2>/dev/null || true)}
  if [[ -z $usb || $usb == *:* ]] ||
     [[ $(quest_property "$usb" ro.product.model) != "Quest 3" ]]; then
    echo "请通过 USB 连接一台 Quest 3 并允许调试，多台 USB 设备时请设置 ANDROID_SERIAL。" >&2
    "$adb_bin" devices -l >&2
    exit 1
  fi
  export ANDROID_SERIAL=$usb
  if [[ $transport == setup ]]; then
    # 首次配置只通过已授权的 USB 设备读取无线地址，不连接其他局域网设备。
    expected_serial=$(quest_property "$usb" ro.serialno)
    [[ -n $expected_serial && $(quest_property "$usb" ro.adb.secure) == 1 ]] ||
      { echo "无法确认 Quest 的 ADB 身份验证状态" >&2; exit 1; }
    ip=$(timeout 5s "$adb_bin" -s "$usb" shell ip -4 -o addr show wlan0 |
      awk '$3=="inet" {split($4,a,"/"); print a[1]; exit}' || true)
    [[ -n $ip ]] || { echo "请先唤醒 Quest 3 并连接与电脑互通的可信 Wi-Fi，随后重试 --setup-wifi。" >&2; exit 1; }
    echo "Quest 3 的 Wi-Fi 地址为 $ip，正在查找加密无线调试端口。"
    if [[ $(timeout 5s "$adb_bin" -s "$usb" shell settings get global adb_wifi_enabled | tr -d "\r") != 1 ]]; then
      echo "请在头显中确认当前网络可信，并允许 Wi-Fi 调试。"
      timeout 5s "$adb_bin" -s "$usb" shell settings put global adb_wifi_enabled 1
    fi
    for ((n=0; n<30; n++)); do
      wifi_port=$(quest_property "$usb" service.adb.tls.port)
      if [[ $wifi_port =~ ^[1-9][0-9]{0,4}$ ]]; then
        endpoint="$ip:$wifi_port"
        break
      fi
      endpoint=$(quest_tls_address "$expected_serial" "$ip")
      [[ -z $endpoint ]] || break
      sleep 1
    done
    if [[ -z $endpoint ]]; then
      echo "未发现这台 Quest 的 ADB TLS 服务。请核对无线调试授权、两端网络互通和 VMware 桥接设置。" >&2
      exit 1
    fi
  fi
elif [[ $transport == wifi && -n ${ANDROID_SERIAL:-} ]]; then
  endpoint=$ANDROID_SERIAL
elif [[ $transport == wifi && -r $wifi_file ]]; then
  if ! read -r endpoint expected_serial < "$wifi_file" || [[ -z $expected_serial ]]; then
    echo "无线连接记录不完整，请重新接 USB 运行 --setup-wifi。" >&2
    exit 1
  fi
  # 系统重启后 TLS 端口可能改变，优先采用同一序列号的新地址。
  current=$(quest_tls_address "$expected_serial" "")
  endpoint=${current:-$endpoint}
elif [[ $transport == wifi ]]; then
  mapfile -t wireless < <("$adb_bin" devices -l | awk '$1 ~ /:[0-9]+$/ && $2 == "device" && /model:Quest_3 / {print $1}')
  if (( ${#wireless[@]} == 1 )); then endpoint=${wireless[0]}; fi
fi

if [[ $transport == wifi || $transport == setup ]]; then
  if [[ ! $endpoint =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}:[1-9][0-9]{0,4}$ ]]; then
    echo "请先接 USB 并运行 $0 --setup-wifi，或用 ANDROID_SERIAL 指定无线 IPv4:端口。仅使用有线连接请加 --usb。" >&2
    exit 1
  fi
  export ANDROID_SERIAL=$endpoint
  for attempt in 1 2 3; do
    if [[ $(timeout 3s "$adb_bin" -s "$endpoint" get-state 2>/dev/null || true) == device ]]; then break; fi
    # 休眠后旧连接可能标为 offline，此时直接 connect 会误报 already connected。
    if timeout 3s "$adb_bin" devices | awk -v id="$endpoint" '$1 == id && $2 == "offline" {found=1} END {exit !found}'; then
      echo "正在重新连接离线的 Quest 3 ($endpoint)"
      timeout 4s "$adb_bin" disconnect "$endpoint" || true
      sleep 0.5
    fi
    timeout 4s "$adb_bin" connect "$endpoint" || true
    sleep 1
  done
  if [[ $(quest_property "$endpoint" ro.product.model) != "Quest 3" ]]; then
    echo "无法连接 Quest 3 ($endpoint)。请先唤醒头显并检查 Wi-Fi。若仍失败，接回 USB，选择“始终允许此计算机”后重新运行 --setup-wifi。" >&2
    exit 1
  fi
  if [[ -n $expected_serial && $(quest_property "$endpoint" ro.serialno) != "$expected_serial" ]]; then
    echo "无线地址对应的头显与配置时不一致，已停止连接。" >&2
    exit 1
  fi
  echo "Quest 3 已通过 Wi-Fi 连接 ($endpoint)"
  if [[ $transport == setup ]]; then
    tmp=$(mktemp "$wifi_file.XXXXXXXX")
    printf '%s %s\n' "$endpoint" "$expected_serial" > "$tmp"
    mv -f -- "$tmp" "$wifi_file"
    echo "连接已验证，可以拔下 USB。运行 $0 --wifi 启动无线 ADB 遥操作。"
    exit 0
  fi
elif [[ $transport == usb ]]; then
  echo "Quest 3 已通过 USB 连接"
fi
child=
mapped=0
restore_proximity=0
quest_power_action() {
  timeout 5s "$adb_bin" shell am broadcast -a "com.oculus.vrpowermanager.$1" >/dev/null
}
cleanup_teleop() {
  if [[ -n $child ]]; then
    kill -TERM "$child" 2>/dev/null || true
    wait "$child" 2>/dev/null || true
  fi
  if (( restore_proximity )); then
    if quest_power_action automation_disable; then
      echo "已请求恢复 Quest 3 佩戴检测"
    else
      printf '未能恢复佩戴检测。恢复连接后执行\n%q -s %q shell am broadcast -a com.oculus.vrpowermanager.automation_disable\n' "$adb_bin" "$ANDROID_SERIAL" >&2
    fi
  fi
  if (( mapped )); then
    if timeout 5s "$adb_bin" reverse --list | awk -v p="tcp:$port" '$2 == p && $3 == p {found=1} END {exit !found}'; then
      timeout 5s "$adb_bin" reverse --remove "tcp:$port" || true
    fi
  fi
}
trap cleanup_teleop EXIT
trap 'exit 129' HUP
# ros2 launch requests a normal shutdown with SIGINT.
if (( ros_control )); then
  trap 'exit 0' INT
else
  trap 'exit 130' INT
fi
trap 'exit 143' TERM
# 端口和节点使用同一份配置，允许通过环境变量临时覆盖。
port=${TELEOP_PORT:-$(awk '$1 == "port:" {print $2; exit}' "$config")}
[[ $port =~ ^[1-9][0-9]{0,4}$ ]] && (( port <= 65535 )) || { echo "端口无效" >&2; exit 1; }
# 局域网和回环可以同时绑定同一端口，避免两个启动脚本同时控制同一套设备。
command -v flock >/dev/null || { echo "请安装 util-linux" >&2; exit 1; }
exec 9>"$state_dir/teleop-$port.lock"
flock -n 9 || { echo "端口 $port 已有遥操作进程在运行。" >&2; exit 1; }
host=127.0.0.1
health_url="http://$host:$port/health"
curl_options=()
node_options=(-p "communication.port:=$port")
if (( ros_control )); then
  node_options+=(-p robot.driver:=ros2_control_interface)
  if [[ -n "${VR_TELEOP_PROFILE:-}" ]]; then
    node_options+=(-p "robot.ros2.profile:=$VR_TELEOP_PROFILE")
  fi
fi
if (( grippers )); then node_options+=(-p robot.ros2.enable_gripper:=true); fi
if [[ $transport == lan ]]; then
  for tool in openssl ip; do
    command -v "$tool" >/dev/null || { echo "局域网直连需要 $tool" >&2; exit 1; }
  done
  [[ -r "$teleop_prefix/share/modi_vr_teleop/web/pair.html" ]] || {
    echo "当前安装版本缺少局域网配对页面，请重新构建 modi_vr_teleop。" >&2
    exit 1
  }
  # 优先选默认路由对应的私网地址，离线局域网可手动指定。
  host=${TELEOP_HOST:-}
  if [[ -z $host ]]; then
    iface=$(ip -4 route show default | awk 'NR == 1 {for(i=1;i<NF;i++) if ($i=="dev") print $(i+1)}')
    host=$(ip -4 -o addr show up scope global | awk -v dev="$iface" '
      $2 !~ /^(docker|br-|veth|virbr|tun|tap|wg)/ &&
      $4 ~ /^(10[.]|192[.]168[.]|172[.](1[6-9]|2[0-9]|3[01])[.])/ {
        split($4,a,"/"); if ($2==dev) preferred=a[1]; if (!first) first=a[1]
      } END {print (preferred ? preferred : first)}')
  fi
  if [[ ! $host =~ ^(10\.|192\.168\.|172\.(1[6-9]|2[0-9]|3[01])\.|127\.) ]] ||
     ! ip -4 -o addr show up | awk -v host="$host" '{split($4,a,"/"); if(a[1]==host) found=1} END {exit !found}'; then
    echo "未找到可用地址。请设置 TELEOP_HOST 为本机的局域网 IPv4 地址。" >&2
    exit 1
  fi
  umask 077
  lan_dir="$state_dir/lan/$host"
  mkdir -p "$lan_dir"
  chmod 700 "$lan_dir"
  # 复用同一地址的证书，避免头显每次启动都要重新核对指纹。
  if [[ ! -s $lan_dir/key.pem || ! -s $lan_dir/cert.pem ]] ||
     ! openssl x509 -in "$lan_dir/cert.pem" -checkend 86400 -noout >/dev/null; then
    openssl req -x509 -newkey ec -pkeyopt ec_paramgen_curve:prime256v1 -nodes \
      -keyout "$lan_dir/key.pem" -out "$lan_dir/cert.pem" -days 365 \
      -subj "/CN=$host" -addext "subjectAltName=IP:$host" \
      -addext "basicConstraints=critical,CA:FALSE" -addext "extendedKeyUsage=serverAuth"
  fi
  if [[ ! -s $lan_dir/token ]]; then
    openssl rand -hex 32 > "$lan_dir/token"
  fi
  chmod 600 "$lan_dir/key.pem" "$lan_dir/token"
  echo "仅在可信局域网内使用。首次访问请核对证书 SHA-256 指纹。"
  openssl x509 -in "$lan_dir/cert.pem" -noout -fingerprint -sha256
  node_options+=(-p "communication.host:=$host" -p "communication.lan_directory:=$lan_dir")
  health_url="https://$host:$port/health"
  curl_options=(--cacert "$lan_dir/cert.pem")
fi
# SDK 在工作目录写入 log/modi.log，安装目录可能只允许读取。
(
  cd -- "$state_dir"
  # 系统服务和当前用户可能无法互写 DDS 共享内存。仅本次节点默认使用 UDPv4。
  export MODI_DDS_DISABLE_SHM="${MODI_DDS_DISABLE_SHM:-1}"
  export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"
  exec "$node" --ros-args "${node_options[@]}"
) &
child=$!
for ((n=0; n<200; n++)); do
  if ! kill -0 "$child" 2>/dev/null; then wait "$child"; exit 1; fi
  if [[ $(curl --noproxy '*' -fs --max-time 1 "${curl_options[@]}" "$health_url" || true) == "$child" ]]; then
    break
  fi
  sleep 0.1
done
(( n < 200 )) || { echo "等待遥操作服务超时" >&2; exit 1; }
if [[ $transport == lan ]]; then
  echo "请在头显中打开 https://$host:$port/ 并配对，随后点击 Start Teleop。"
  echo "直连模式保留佩戴检测。断线后请松开握键和摇杆，重连后重新握持。按 Ctrl+C 退出。"
  wait "$child"
  child=
  exit 0
fi
existing=$("$adb_bin" reverse --list | awk -v p="tcp:$port" '$2 == p {print $3}')
if [[ -z $existing ]]; then
  "$adb_bin" reverse --no-rebind "tcp:$port" "tcp:$port"
  mapped=1
elif [[ $existing != "tcp:$port" ]]; then
  echo "头显端口已被其他程序映射" >&2
  exit 1
fi
if (( keep_awake )); then
  # 在发送前标记，确保发送途中收到退出信号也会尝试恢复佩戴检测。
  restore_proximity=1
  if ! quest_power_action prox_close; then
    echo "无法请求 Quest 3 保持唤醒，请检查 ADB 连接" >&2
    exit 1
  fi
  echo "已请求 Quest 3 保持唤醒。摘下前松开两侧握键，断开连接前请先按 Ctrl+C。"
else
  echo "保留 Quest 3 佩戴检测，摘下头显可能暂停遥操作。"
fi
"$adb_bin" shell am start -a android.intent.action.VIEW -d "http://localhost:$port/" -p com.oculus.browser
echo "请在 Quest 3 点击 Start Teleop，按 Ctrl+C 退出"
wait "$child"
child=
