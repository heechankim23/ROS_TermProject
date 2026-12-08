# SCOOTOVER 한 줄 명령 모음. 저장소 루트에서:  source tools/sc_aliases.sh
# (~/.bashrc 에 "source <저장소>/tools/sc_aliases.sh" 를 넣으면 매번 안 해도 된다)
#
#   sc-build              colcon build + 환경 불러오기
#   sc-run k08            Gazebo 화면 + 4배속으로 시나리오 하나 (여러 개: sc-run k08 k13)
#   sc-kin                Gazebo 없이 33개 전부, 2개씩 동시에 (가장 빠름)
#   sc-result             가장 최근 실행의 통과/부분 요약
#   sc-replay             리플레이를 브라우저로
#   sc-watch              실행 중 상태 (/ops_status 의 지금·이유·적재) 를 1초마다
#   sc-tmux k08           tmux 한 창에 [실행 | 상태 | 대기열] 3칸으로 띄움
#   sc-dock               precise 도킹 오프라인 평가 (ROS 없이)

SC_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

sc-build() { (cd "$SC_ROOT" && colcon build --symlink-install) && source "$SC_ROOT/install/setup.bash"; }
sc-env()   { source /opt/ros/humble/setup.bash && source "$SC_ROOT/install/setup.bash"; }
sc-run()   { (cd "$SC_ROOT" && ./run_all_knu.sh --gui --rtf 4 "$@"); }
sc-kin()   { (cd "$SC_ROOT" && ./run_all_knu.sh --kinematic -j 2 "$@"); }
sc-result() { cat "$(ls -td "$SC_ROOT"/results/knu_*/ | head -1)summary.txt"; }
sc-replay() { xdg-open "$SC_ROOT/results/ops_replay.html"; }
sc-watch() {
  ros2 topic echo --field data /ops_status std_msgs/msg/String | python3 -u -c '
import json, sys
for line in sys.stdin:
    line = line.strip()
    if not line.startswith("{"):
        continue
    try:
        s = json.loads(line)
    except ValueError:
        continue
    m = s.get("mission", {})
    print(f"[{s.get(\"t\", 0):7.1f}] {m.get(\"phase_ko\", \"\")} | {m.get(\"dest\", \"\")} | 적재 {m.get(\"load\")}/{m.get(\"capacity\")} | 배터리 {m.get(\"battery\")}")
'
}
sc-tmux() {
  local s=scootover
  tmux kill-session -t "$s" 2>/dev/null
  tmux new-session -d -s "$s" -c "$SC_ROOT" "bash -ic 'source tools/sc_aliases.sh; sc-env; sc-run ${*:-k08}; exec bash'"
  tmux split-window -h -t "$s" -c "$SC_ROOT" "bash -ic 'source tools/sc_aliases.sh; sc-env; sleep 15; sc-watch; exec bash'"
  tmux split-window -v -t "$s" -c "$SC_ROOT" "bash -ic 'source tools/sc_aliases.sh; sc-env; sleep 15; ros2 service call /get_queue kickboard_interfaces/srv/GetQueue; exec bash'"
  tmux attach -t "$s"
}
sc-dock() { python3 "$SC_ROOT/tools/eval_precise_dock.py" --timeout 90 "$@"; }
