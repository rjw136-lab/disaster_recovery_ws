#!/usr/bin/env python3
"""
=================================================================================================
Project: Disaster Recovery TurtleBot3 Burger System
Script : start.py (One-Touch Master Launcher & Supervisor)
Author : Kyungpook National University / Jong Woo Ro
Usage  :
    start.py                # Standard Mode (AI + SLAM/RViz background, Teleop in foreground)
    start.py --tmux         # Cockpit Mode (Tmux multi-pane dashboard)
    start.py --host-only    # Launch only Host PC nodes (skip robot remote launch)
    start.py --robot-only   # Launch only Robot onboard nodes via SSH
    start.py --stop         # End robot and host nodes; exit code 1 when the robot did not confirm it
    start.py --status       # Check system, network, and node status
=================================================================================================
"""

import os
import sys
import time
import signal
import socket
import getpass
import ipaddress
import argparse
import subprocess

# Optional paramiko import for remote robot SSH orchestration
try:
    import paramiko
    PARAMIKO_AVAILABLE = True
except ImportError:
    PARAMIKO_AVAILABLE = False


# ===============================================================================================
# ANSI Styling & Colors
# ===============================================================================================
class Colors:
    RESET = "\033[0m"
    BOLD = "\033[1m"
    DIM = "\033[2m"
    RED = "\033[31m"
    GREEN = "\033[32m"
    YELLOW = "\033[33m"
    BLUE = "\033[34m"
    MAGENTA = "\033[35m"
    CYAN = "\033[36m"
    WHITE = "\033[37m"
    BG_RED = "\033[41m"
    BG_BLUE = "\033[44m"


def print_banner():
    banner = f"""
{Colors.CYAN}{Colors.BOLD}========================================================================================
  🚨  재난구조로봇 원터치 마스터 런처 (Disaster Recovery System)  🚨
========================================================================================{Colors.RESET}
  {Colors.BOLD}Host Station{Colors.RESET} : Windows 11 WSL2 · i7-8700 CPU · GTX 1050 Ti GPU · ROS 2 Humble
  {Colors.BOLD}AI Workload {Colors.RESET} : YOLO26n (GPU CUDA 가속) + Faster-Whisper base (GPU CUDA INT8 가속)
  {Colors.BOLD}VRAM Safety {Colors.RESET} : 4GB VRAM 통합 GPU 가속 (YOLO26n + Whisper INT8, 실패 시 CPU 폴백)
  {Colors.BOLD}Robot Target{Colors.RESET} : TurtleBot3 Burger (Raspberry Pi 4 · OpenCR · LDS-01 · MQ-2)
  {Colors.BOLD}Safety Rule {Colors.RESET} : Heartbeat 10Hz · Teleop Remap -> /cmd_vel_remote · Zero-Lag Vision
{Colors.CYAN}========================================================================================{Colors.RESET}
"""
    print(banner)


def log_info(msg):
    print(f"{Colors.CYAN}[INFO]{Colors.RESET} {msg}")


def log_ok(msg):
    print(f"{Colors.GREEN}{Colors.BOLD}[  OK  ]{Colors.RESET} {msg}")


def log_warn(msg):
    print(f"{Colors.YELLOW}[WARN]{Colors.RESET} {msg}")


def log_err(msg):
    print(f"{Colors.RED}{Colors.BOLD}[FAIL]{Colors.RESET} {msg}")


def log_step(step_idx, total_steps, title):
    print(f"\n{Colors.MAGENTA}{Colors.BOLD}▶ [{step_idx}/{total_steps}] {title}{Colors.RESET}")
    print("-" * 70)


# ===============================================================================================
# Configuration Constants
# ===============================================================================================
WORKSPACE_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
if not os.path.isdir(os.path.join(WORKSPACE_DIR, "src", "disaster_recovery")):
    WORKSPACE_DIR = os.path.expanduser("~/disaster_recovery_ws")
WS_SETUP_SCRIPT = os.path.join(WORKSPACE_DIR, "install", "setup.bash")
ROS_SETUP_SCRIPT = "/opt/ros/humble/setup.bash"
# The map settings of this package keep Cartographer on the robot's clock (#127)
CARTOGRAPHER_LAUNCH = (
    "ros2 launch turtlebot3_cartographer cartographer.launch.py use_rviz:=false "
    f"cartographer_config_dir:={WORKSPACE_DIR}/src/disaster_recovery/config "
    "configuration_basename:=turtlebot3_lds_2d_robot_clock.lua"
)
VENV_DIR = os.path.expanduser("~/ros2_ai_venv")
VENV_ACTIVATE = os.path.join(VENV_DIR, "bin", "activate")
YOLO_MODEL_PATH = os.path.expanduser("~/yolo26n.pt")
LOG_DIR = "/tmp/disaster_recovery"

ROBOT_ADDRESSES = {
    "lan": os.environ.get("TB3_LAN_IP", "").strip(),
    "tailscale": os.environ.get("TB3_TAILSCALE_IP", "").strip(),
}
DEFAULT_ROBOT_CANDIDATE_IPS = [addr for addr in ROBOT_ADDRESSES.values() if addr]
TAILSCALE_SETTINGS = "~/ros_tailscale.sh"   # on the PC and on the robot. With it on one side only, no topic arrives
WEB_URL = "http://localhost:8080"
DEFAULT_ROBOT_USER = os.environ.get("TB3_ROBOT_USER") or getpass.getuser()
SSH_KEY_PUB = os.path.expanduser("~/.ssh/id_ed25519.pub")
SSH_KEY_PRIV = os.path.expanduser("~/.ssh/id_ed25519")
SSH_LOGIN_TIMEOUT_S = 10    # Tailscale may wait for one more login in the browser (#124)

# scripts/rpi/stop_all.sh ends with this line only after it has looked twice and found no node left
ROBOT_STOP_CONFIRMED = "✅ 확인 완료: 로봇에 남은 프로그램이 없습니다."
ROBOT_STOP_TIMEOUT_S = 40   # without a new line: the script looks for about 25 s, then moves the logs for up to 10 s
ROBOT_STOP_COMMAND = "bash ~/disaster_recovery_ws/scripts/rpi/stop_all.sh"
# Only looks, with the lists of the same script: "pgrep 0" something runs, "pgrep 1" nothing runs, else not known
ROBOT_LOOK_COMMAND = (
    "eval \"$(grep -E \"^(NODES|BASE)='\" ~/disaster_recovery_ws/scripts/rpi/stop_all.sh)\"; "
    "pgrep -f \"${NODES:?}|${BASE:?}\" > /dev/null; echo \"pgrep $?\"")

# Every node that this launcher starts on the PC, with the launch processes above them
HOST_NODES = (
    "host_station.launch|host_ai_pipeline|semantic_map_node|web_telemetry_node|"
    "cartographer.launch|cartographer_ros|cartographer_node|rviz2|teleop_twist_keyboard|wasd_teleop"
)
LAUNCHER = r"^[^ ]*python[^ ]* [^ ]*start\.py"     # this program, also in another window


# ===============================================================================================
# Pre-Flight System Checker
# ===============================================================================================
class PreFlightChecker:
    @staticmethod
    def check_all():
        log_step(1, 4, "호스트 PC 사전 환경 점검 (Pre-Flight Checks)")
        all_ok = True

        # 1. ROS 2 Installation Check
        if os.path.exists(ROS_SETUP_SCRIPT):
            log_ok(f"ROS 2 Humble 설치 확인: {ROS_SETUP_SCRIPT}")
        else:
            log_err(f"ROS 2 Humble setup.bash를 찾을 수 없습니다: {ROS_SETUP_SCRIPT}")
            all_ok = False

        # 2. Workspace Build Check
        if os.path.exists(WS_SETUP_SCRIPT):
            log_ok(f"재난구조 워크스페이스 빌드 확인: {WS_SETUP_SCRIPT}")
        else:
            log_warn(f"워크스페이스가 빌드되지 않았습니다 ({WS_SETUP_SCRIPT}). 빌드를 시도합니다...")
            ret = subprocess.call(
                f"bash -c 'source {ROS_SETUP_SCRIPT} && cd {WORKSPACE_DIR} && "
                "colcon build --symlink-install --packages-select disaster_recovery'",
                shell=True
            )
            if ret == 0:
                log_ok("워크스페이스 빌드 성공 완료.")
            else:
                log_err("워크스페이스 빌드 실패. disaster_recovery 패키지를 확인하세요.")
                all_ok = False

        # 3. Model Weights Check
        if os.path.exists(YOLO_MODEL_PATH):
            log_ok(f"YOLO26n 모델 가중치 파일 확인: {YOLO_MODEL_PATH}")
        else:
            log_warn(f"{YOLO_MODEL_PATH} 가 없습니다. 기본 YOLO 가중치를 다운로드/사용합니다.")

        # 4. Virtualenv Check
        if os.path.exists(VENV_ACTIVATE):
            log_ok(f"전용 가상환경 연동 확인: {VENV_DIR} (ROS 2 패키지 격리)")

        # 5. Hardware Compute Partitioning (GTX 1050 Ti VRAM Protection)
        try:
            import torch
            if torch.cuda.is_available():
                gpu_name = torch.cuda.get_device_name(0)
                vram_gb = torch.cuda.get_device_properties(0).total_memory / (1024**3)
                log_ok(
                    f"GPU 가속: {gpu_name} ({vram_gb:.1f}GB VRAM) -> "
                    "YOLO26n 비전 AI + Faster-Whisper base (CUDA INT8) 동시 가속"
                )
            else:
                log_warn("CUDA 사용 불가. CPU 모드로 추론합니다 (FPS 저하 가능성 있음).")
        except ImportError:
            log_warn("PyTorch가 감지되지 않았습니다. CPU Fallback 모드로 동작합니다.")

        # 6. Environment Variables & WSLg GUI Display Protection
        os.environ["TURTLEBOT3_MODEL"] = "burger"
        os.environ["ROS_DOMAIN_ID"] = "0"
        os.environ["ROS_LOCALHOST_ONLY"] = "0"
        os.environ["PYTHONUNBUFFERED"] = "1"
        if not os.environ.get("DISPLAY"):
            os.environ["DISPLAY"] = ":0"
        if not os.environ.get("WAYLAND_DISPLAY"):
            os.environ["WAYLAND_DISPLAY"] = "wayland-0"
        if not os.environ.get("XDG_RUNTIME_DIR"):
            os.environ["XDG_RUNTIME_DIR"] = f"/run/user/{os.getuid()}"
        if not os.environ.get("PULSE_SERVER"):
            os.environ["PULSE_SERVER"] = "unix:/mnt/wslg/PulseServer"
        log_ok(f"ROS 및 GUI 디스플레이 환경 준비 완료 (MODEL=burger, DOMAIN_ID=0, DISPLAY={os.environ['DISPLAY']})")

        # Create log dir
        os.makedirs(LOG_DIR, exist_ok=True)
        log_ok(f"실시간 로그 디렉토리 준비: {LOG_DIR}")

        return all_ok


# ===============================================================================================
# Network & Robot SSH Controller
# ===============================================================================================
class RobotManager:
    def __init__(self, target_ip=None, user=DEFAULT_ROBOT_USER):
        self.user = user
        self.ip = target_ip
        self.ssh_client = None
        self.use_password = None

    def detect_active_ip(self):
        log_step(2, 4, "로봇 네트워크 및 통신 상태 확인")
        if self.ip:
            candidates = [self.ip]
        else:
            candidates = DEFAULT_ROBOT_CANDIDATE_IPS

        active_ip = next((address for address in candidates if answers(address)), None)
        if not active_ip:
            log_warn("로봇 IP에 자동으로 연결할 수 없습니다.")
            return None

        log_ok(f"로봇 감지 성공: {active_ip} (Ping OK & SSH Port 22 OPEN)")
        self.ip = active_ip
        return active_ip

    def connect_ssh(self, password=None, allow_prompt=True):
        if not PARAMIKO_AVAILABLE:
            log_warn("paramiko 모듈이 설치되어 있지 않아 자동 SSH 원격 제어가 비활성화됩니다.")
            return False

        if not self.ip:
            return False

        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())

        # 1. Try public key authentication first
        if os.path.exists(SSH_KEY_PRIV) and not password:
            try:
                client.connect(
                    hostname=self.ip,
                    username=self.user,
                    key_filename=SSH_KEY_PRIV,
                    timeout=3,
                    auth_timeout=SSH_LOGIN_TIMEOUT_S
                )
                self.ssh_client = client
                log_ok("로봇 SSH 공개키 무암호 인증 성공!")
                return True
            except Exception as e:
                log_warn(f"로봇 SSH 공개키 로그인 실패: {e}")
                log_info(f"이유를 보려면 터미널에서 ssh {self.user}@{self.ip} 를 실행하세요. Tailscale 로그인 링크가 나올 수 있습니다.")

        # If prompt is not allowed or stdin is not a tty, don't block
        if not password and (not allow_prompt or not sys.stdin.isatty()):
            return False

        # 2. Try password authentication
        current_password = password
        if not current_password:
            print(f"\n{Colors.YELLOW}[?] 로봇({self.user}@{self.ip})의 SSH 비밀번호 입력 (Enter 시 건너뛰고 수동 모드 진행):{Colors.RESET}")
            try:
                current_password = getpass.getpass("    Password: ")
            except (KeyboardInterrupt, EOFError):
                return False

        if not current_password:
            log_info("비밀번호 입력을 건너뜁니다.")
            return False

        try:
            client.connect(
                hostname=self.ip,
                username=self.user,
                password=current_password,
                timeout=4,
                auth_timeout=SSH_LOGIN_TIMEOUT_S
            )
            self.ssh_client = client
            self.use_password = current_password
            log_ok("로봇 SSH 비밀번호 인증 성공!")

            # Auto-install SSH key to robot if not present so user never needs password again
            self._deploy_ssh_key_if_needed()
            return True
        except Exception as e:
            log_err(f"로봇 SSH 연결 실패: {e}")
            return False

    def _deploy_ssh_key_if_needed(self):
        """Automatically installs ~/.ssh/id_ed25519.pub onto robot for future passwordless login."""
        if not os.path.exists(SSH_KEY_PUB) or not self.ssh_client:
            return
        try:
            with open(SSH_KEY_PUB, "r") as f:
                pub_key = f.read().strip()
            setup_cmd = (
                f"mkdir -p ~/.ssh && chmod 700 ~/.ssh && "
                f"touch ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys && "
                f"grep -qxF '{pub_key}' ~/.ssh/authorized_keys || echo '{pub_key}' >> ~/.ssh/authorized_keys"
            )
            self.ssh_client.exec_command(setup_cmd)
            log_ok("✨ 호스트 PC SSH 공개키를 로봇에 자동 등록했습니다! (다음부터 암호 입력 불필요)")
        except Exception as e:
            log_warn(f"SSH 키 자동 등록 실패: {e}")

    def is_robot_running(self):
        if not self.ssh_client:
            return False
        try:
            # Use bracket regex trick to exclude SSH wrapper/pgrep process itself
            stdin, stdout, stderr = self.ssh_client.exec_command(
                "pgrep -f '[t]urtlebot3_ros|[t]urtlebot3_node|[r]ecovery_controller' || true"
            )
            out = stdout.read().decode().strip()
            pids = [p for p in out.split() if p.isdigit()]
            return len(pids) > 0
        except Exception:
            return False

    def robot_nodes_left(self):
        """True: something runs on the robot, False: nothing runs, None: it could not be checked."""
        if not self.ssh_client:
            return None
        try:
            stdout = self.ssh_client.exec_command(ROBOT_LOOK_COMMAND, timeout=SSH_LOGIN_TIMEOUT_S)[1]
            return {"pgrep 0": True, "pgrep 1": False}.get(stdout.read().decode(errors="replace").strip())
        except Exception:
            return None

    def running_with_tailscale(self):
        """The robot may have been started by hand, with or without ROS_TAILSCALE=1."""
        assert self.ssh_client is not None
        stdout = self.ssh_client.exec_command(
            "grep -zc '^RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' /proc/$(pgrep -f '[t]urtlebot3_ros' | head -1)/environ",
            timeout=SSH_LOGIN_TIMEOUT_S)[1]
        return stdout.read().decode().strip() == "1"

    def start_robot_onboard(self):
        log_step(3, 4, "로봇 온보드(RPi 4) 노드 시작")
        tailscale = is_tailscale(self.ip)
        if not self.ssh_client:
            log_warn("SSH 연결이 없어 로봇 온보드 노드를 원격 실행할 수 없습니다.")
            print(f"  {Colors.BOLD}👉 로봇 터미널에서 다음 명령을 직접 실행하세요:{Colors.RESET}")
            settings = "ROS_TAILSCALE=1 " if tailscale else ""
            print(f"     {settings}bash ~/disaster_recovery_ws/scripts/rpi/start_all.sh\n")
            return False

        if self.is_robot_running():
            log_ok("로봇 온보드 노드가 이미 정상 동작 중입니다.")
            running_with = self.running_with_tailscale()
            if running_with != tailscale:
                log_warn(f"로봇이 {'Tailscale' if running_with else '일반'} 설정으로 켜져 있어 PC를 거기에 맞춥니다.")
                use_connection(running_with)
            return True

        log_info("로봇에서 Bringup + camera_ros + 재난 복귀 노드를 통합 실행합니다...")
        start_cmd = (
            "nohup bash -c '"
            "export TURTLEBOT3_MODEL=burger; "
            "export LDS_MODEL=LDS-01; "
            "export ROS_DOMAIN_ID=0; "
            "export ROS_LOCALHOST_ONLY=0; "
            f"{'export ROS_TAILSCALE=1; ' if tailscale else ''}"
            "source /opt/ros/humble/setup.bash; "
            "if [ -f ~/disaster_recovery_ws/install/setup.bash ]; then "
            "source ~/disaster_recovery_ws/install/setup.bash; fi; "
            "bash ~/disaster_recovery_ws/scripts/rpi/start_all.sh' > /tmp/robot_bringup.log 2>&1 &"
        )
        self.ssh_client.exec_command(start_cmd)

        # Wait for robot nodes to appear
        log_info("로봇 온보드 센서 및 노드 초기화 대기 중 (약 7초)...")
        for i in range(12):
            time.sleep(1)
            if self.is_robot_running():
                log_ok("로봇 온보드 통합 런칭 완료! (모터, LDS-01 라이다, 카메라, 워치독 활성화)")
                return True

        log_warn("로봇 프로세스 시작 신호를 전송했습니다. (/tmp/robot_bringup.log 확인 가능)")
        return True

    def stop_robot_onboard(self):
        """End every robot node. True only when the robot has checked that none is left."""
        if not self.ssh_client:
            return False
        log_info("로봇에 종료 명령을 보내고 정말 꺼졌는지 확인합니다. 로그 저장을 포함해 최대 35초쯤 걸립니다...")
        try:
            # scripts/rpi/stop_all.sh knows every node to stop, including the launch that restarts the watchdog.
            stdout = self.ssh_client.exec_command(ROBOT_STOP_COMMAND, timeout=ROBOT_STOP_TIMEOUT_S)[1]
            answer = stdout.read().decode(errors="replace")
        except Exception as e:
            log_err(f"로봇의 답을 받지 못했습니다: {e or type(e).__name__}")
            return False
        # not the name of a program that is left: splitlines() would also split at a \r in it
        if answer.strip().split("\n")[-1] == ROBOT_STOP_CONFIRMED:
            for line in answer.splitlines():
                if line.startswith("⚠"):      # logs that are still only in the robot's memory (#161)
                    log_warn(line[1:].strip())
            log_ok("로봇에 남은 프로그램이 없는 것을 확인했습니다.")
            return True
        log_err("로봇이 꺼진 것을 확인하지 못했습니다. 로봇의 답:")
        print(answer.strip() or "(없음)")
        return False

    def close(self):
        if self.ssh_client:
            self.ssh_client.close()


# ===============================================================================================
# Host PC Subprocess Orchestrator
# ===============================================================================================
class HostProcessManager:
    def __init__(self):
        self.processes = {}
        self.log_handles = {}
        self.running = True

    def launch(self, name, command, log_file, env=None):
        full_env = os.environ.copy()
        if env:
            full_env.update(env)

        disp = full_env.get("DISPLAY", ":0")
        wayl = full_env.get("WAYLAND_DISPLAY", "wayland-0")
        xdg = full_env.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
        pulse = full_env.get("PULSE_SERVER", "unix:/mnt/wslg/PulseServer")
        full_env["DISPLAY"] = disp
        full_env["WAYLAND_DISPLAY"] = wayl
        full_env["XDG_RUNTIME_DIR"] = xdg
        full_env["PULSE_SERVER"] = pulse

        venv_cmd = f"[ -f {VENV_ACTIVATE} ] && source {VENV_ACTIVATE} && " if os.path.exists(VENV_ACTIVATE) else ""
        wrapped_cmd = (
            f"bash -c 'source {ROS_SETUP_SCRIPT} && "
            f"{venv_cmd}"
            f"source {WS_SETUP_SCRIPT} && "
            f"export TURTLEBOT3_MODEL=burger && "
            f"export ROS_DOMAIN_ID=0 && "
            f"export DISPLAY={disp} && "
            f"export WAYLAND_DISPLAY={wayl} && "
            f"export XDG_RUNTIME_DIR={xdg} && "
            f"export PULSE_SERVER={pulse} && "
            f"exec {command}'"
        )

        log_path = os.path.join(LOG_DIR, log_file)
        f_log = open(log_path, "w", encoding="utf-8")
        self.log_handles[name] = f_log

        proc = subprocess.Popen(
            wrapped_cmd,
            shell=True,
            stdout=f_log,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid,
            env=full_env
        )
        self.processes[name] = {
            "proc": proc,
            "cmd": command,
            "log": log_path,
        }
        log_ok(f"[{name}] 시작 완료 (PID: {proc.pid}) -> 로그: {log_path}")
        return proc

    def stop_all(self):
        """End the nodes of this session. True when no node is left on the PC."""
        if not self.processes:      # after --tmux the nodes belong to the tmux session
            return stop_host_nodes()

        print(f"\n{Colors.YELLOW}[STOP] Host PC 노드를 안전하게 종료합니다...{Colors.RESET}")
        for name, pinfo in reversed(list(self.processes.items())):
            proc = pinfo["proc"]
            if proc.poll() is None:
                try:
                    # Send SIGINT to process group
                    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                    log_info(f"[{name}] SIGINT 전송됨...")
                except Exception:
                    pass

        # Wait up to 3 seconds for graceful shutdown
        end_time = time.time() + 3.0
        for name, pinfo in self.processes.items():
            proc = pinfo["proc"]
            while time.time() < end_time and proc.poll() is None:
                time.sleep(0.1)

            if proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    log_warn(f"[{name}] 강제 종료(SIGKILL) 처리되었습니다.")
                except Exception:
                    pass

        # Close log handles
        for f in self.log_handles.values():
            try:
                f.close()
            except Exception:
                pass

        # Clean any remaining ROS lingering processes
        return stop_host_nodes()


# ===============================================================================================
# Connection between the PC and the robot
# ===============================================================================================
def answers(address):
    """True when the address answers a ping and its SSH port is open."""
    if subprocess.run(["ping", "-c", "1", "-W", "1", address],
                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode != 0:
        return False
    try:
        socket.create_connection((address, 22), timeout=1.5).close()
        return True
    except OSError:
        log_warn(f"IP {address} 응답은 있으나 SSH 포트(22)가 닫혀있습니다.")
        return False


def is_tailscale(address):
    try:
        return ipaddress.ip_address(address) in ipaddress.ip_network("100.64.0.0/10")
    except ValueError:      # a host name
        return False


def choose_address(args):
    """The robot's address: as given, as answered by the user, or the first that answers. None when none does."""
    if args.robot_ip:
        return args.robot_ip
    if args.net:
        address = ROBOT_ADDRESSES[args.net]
        if not address:
            log_err(f"TB3_{args.net.upper()}_IP 또는 --robot-ip를 지정하라.")
            raise SystemExit(2)
        return address
    if not DEFAULT_ROBOT_CANDIDATE_IPS:
        return None
    up = {address: answers(address) for address in DEFAULT_ROBOT_CANDIDATE_IPS}
    best = next((address for address in up if up[address]), None)
    if not sys.stdin.isatty():
        return best
    print(f"\n{Colors.BOLD}로봇과 어떻게 연결할까요?{Colors.RESET}")
    names = {"lan": "일반 SSH (같은 공유기)", "tailscale": "Tailscale"}
    for number, address in enumerate(up, 1):
        name = next(names[key] for key, ip in ROBOT_ADDRESSES.items() if ip == address)
        print(f"  {number}) {name}  {address}  {'응답 있음' if up[address] else '응답 없음'}")
    choices = {str(number): address for number, address in enumerate(up, 1)}
    if best:
        choices[""] = best
    hint = f" (Enter = {list(up).index(best) + 1})" if best else ""
    while True:
        print(f"번호를 고르세요{hint}: ", end="", flush=True)
        reply = input().strip()
        if reply in choices:
            return choices[reply]


def use_connection(tailscale):
    """Give the PC nodes the same DDS settings as the robot. They are inherited from this process."""
    names = ("RMW_IMPLEMENTATION", "CYCLONEDDS_URI")
    for name in names:      # also those that the shell still has from an earlier session
        os.environ.pop(name, None)
    if not tailscale:
        return
    script = os.path.expanduser(TAILSCALE_SETTINGS)
    if not os.path.exists(script):
        log_err(f"이 PC에 Tailscale용 통신 설정 파일 {TAILSCALE_SETTINGS}이 없습니다. 이대로 켜면 로봇과 토픽이 오가지 않습니다.")
        sys.exit(1)
    values = subprocess.run(
        ["bash", "-c", 'source "$0" > /dev/null; printf "%s\\n" "$RMW_IMPLEMENTATION" "$CYCLONEDDS_URI"', script],
        stdout=subprocess.PIPE, text=True, check=True).stdout.splitlines()
    os.environ.update(zip(names, values))


# ===============================================================================================
# Execution Modes
# ===============================================================================================
def run_default_mode(robot_mgr, pm, args):
    """
    Standard Mode:
    - Runs Host AI Pipeline in background
    - Runs Cartographer SLAM & RViz in background
    - Runs Interactive Teleoperation directly in the foreground terminal
    - Captures Ctrl+C for unified graceful shutdown
    """
    log_step(4, 4, "Host PC 관제 및 텔레옵(Teleoperation) 시작")

    # 1. Launch Host AI Pipeline
    ai_cmd = (
        f"ros2 launch disaster_recovery host_station.launch.py "
        f"yolo_model_path:={YOLO_MODEL_PATH} "
        f"image_topic:=/camera/image_raw/compressed "
        f"use_compressed:=true "
        f"rotation_angle:=270 "
        f"show_window:=true "
        f"heartbeat_rate_hz:=10.0 "
        f"whisper_device:=cuda "
        f"whisper_model_size:=base "
        f"whisper_compute_type:=int8"
    )
    pm.launch("Host_AI_Pipeline", ai_cmd, "host_ai.log")
    time.sleep(1.5)

    # 2. Launch Cartographer SLAM (with RobotModel RViz2)
    if not args.no_cartographer:
        rviz_cfg = os.path.join(WORKSPACE_DIR, "src", "disaster_recovery", "config", "disaster_cartographer.rviz")
        pm.launch("Cartographer_SLAM", CARTOGRAPHER_LAUNCH, "cartographer.log")
        rviz_cmd = f"ros2 run rviz2 rviz2 -d {rviz_cfg}"
        pm.launch("RViz2_Station", rviz_cmd, "rviz2.log")
        time.sleep(1.5)

    # 3. Guide & Teleop Launch
    safety_title = "💡 안전 및 시스템 상태:"
    teleop_banner = f"""
{Colors.GREEN}{Colors.BOLD}========================================================================================
  🎮  WASD 직관 텔레옵(Teleoperation) 원격 조종 제어판 활성화!
========================================================================================{Colors.RESET}
  조종 키 안내:
        {Colors.BOLD}[ W ] / [ ↑ ]{Colors.RESET} : 직진 전진 (Linear X)
  {Colors.BOLD}[ A ] / [ ← ]{Colors.RESET}     {Colors.BOLD}[ D ] / [ → ]{Colors.RESET} : 좌회전 / 우회전 (제자리 선회)
        {Colors.BOLD}[ S ] / [ ↓ ]{Colors.RESET} : 직진 후진

  특수 조작:
      {Colors.BOLD}[ Q ] / [ E ]{Colors.RESET}         : 전진 좌회전 / 전진 우회전 (곡선 주행)
      {Colors.RED}{Colors.BOLD}[ Space ] / [ K ]{Colors.RESET}     : 즉시 긴급 정지 (Emergency Stop)
      {Colors.CYAN}[ + ] / [ - ]{Colors.RESET}         : 주행 선속도 ±0.02 m/s 조절
      {Colors.CYAN}[ ] ] / [ [ ]{Colors.RESET}         : 선회 각속도 ±0.10 rad/s 조절
      {Colors.YELLOW}[ C ]{Colors.RESET}                 : 크루즈 모드 (ON: 키 떼도 주행 유지 / OFF: 키 떼면 자동 감속)
      {Colors.YELLOW}Ctrl + C{Colors.RESET}              : 전체 재난구조 시스템 안전 종료

  {Colors.BOLD}{safety_title}{Colors.RESET}
  - 텔레옵은 워치독 게이트웨이인 {Colors.CYAN}/cmd_vel_remote{Colors.RESET} 로 안전하게 송출됩니다.
  - Heartbeat(10Hz)가 지속 송출되는 동안만 수동 주행이 허용됩니다.
  - OpenCV 영상 창 및 Cartographer 2D SLAM 지도 창이 백그라운드 구동 중입니다.
{Colors.GREEN}========================================================================================{Colors.RESET}
"""
    print(teleop_banner)

    if args.no_teleop:
        log_info("--no-teleop 옵션이 지정되어 백그라운드 모니터링을 유지합니다. (종료: Ctrl+C)")
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            pass
        return

    # Run Teleop in foreground so terminal catches arrow/letter keys
    wasd_script = os.path.expanduser("~/wasd_teleop.py")
    if args.legacy_teleop or not os.path.exists(wasd_script):
        teleop_cmd = (
            f"bash -c 'source {ROS_SETUP_SCRIPT} && "
            f"ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_remote'"
        )
    else:
        teleop_cmd = (
            f"bash -c 'source {ROS_SETUP_SCRIPT} && "
            f"python3 {wasd_script} topic:=/cmd_vel_remote'"
        )

    try:
        subprocess.run(teleop_cmd, shell=True)
    except KeyboardInterrupt:
        pass


def run_web_mode(pm):
    """The web screen instead of RViz and the keyboard teleop. It starts the AI, the heartbeat and the map by itself."""
    log_step(4, 4, "웹 관제 화면 시작")
    os.chdir(WORKSPACE_DIR)     # semantic_map_node saves its map in ./semantic_maps
    web = pm.launch("Web_HUD", "ros2 run disaster_recovery web_telemetry_node", "web_hud.log")
    log_ok(f"브라우저에서 {WEB_URL} 을 여세요. 끝내려면 이 창에서 Ctrl+C를 누르세요.")
    while web.poll() is None:
        time.sleep(1)
    log_err(f"웹 관제가 꺼졌습니다. 이유는 {LOG_DIR}/web_hud.log 에 있습니다.")


def run_tmux_mode(robot_mgr, args):
    """
    Launches a dedicated tmux cockpit dashboard with split panes.
    """
    log_step(4, 4, "Tmux 콕핏 대시보드 모드 시작")
    session_name = "disaster_station"

    # Kill existing session if present
    subprocess.call(f"tmux kill-session -t {session_name} 2>/dev/null || true", shell=True)

    # Pane 0: Teleoperation (top)
    wasd_script = os.path.expanduser("~/wasd_teleop.py")
    if args.legacy_teleop or not os.path.exists(wasd_script):
        teleop_cmd = (
            f"source {ROS_SETUP_SCRIPT} && "
            f"ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_remote"
        )
    else:
        teleop_cmd = (
            f"source {ROS_SETUP_SCRIPT} && "
            f"python3 {wasd_script} topic:=/cmd_vel_remote"
        )
    settings = " ".join(f"-e {name}={os.environ[name]}" for name in ("RMW_IMPLEMENTATION", "CYCLONEDDS_URI")
                        if name in os.environ)
    subprocess.call(
        f"tmux new-session -d {settings} -s {session_name} -n 'Mission_Control' '{teleop_cmd}'", shell=True)

    # Split horizontally for logs
    subprocess.call(f"tmux split-window -v -t {session_name}:0", shell=True)

    # Pane 1 (bottom left): Host AI Pipeline
    venv_cmd = f"[ -f {VENV_ACTIVATE} ] && source {VENV_ACTIVATE} && " if os.path.exists(VENV_ACTIVATE) else ""
    ai_cmd = (
        f"source {ROS_SETUP_SCRIPT} && {venv_cmd}source {WS_SETUP_SCRIPT} && "
        f"ros2 launch disaster_recovery host_station.launch.py "
        f"yolo_model_path:={YOLO_MODEL_PATH} "
        f"whisper_device:=cuda "
        f"whisper_model_size:=base "
        f"whisper_compute_type:=int8"
    )
    subprocess.call(f"tmux send-keys -t {session_name}:0.1 '{ai_cmd}' C-m", shell=True)

    # Split bottom vertically
    subprocess.call(f"tmux split-window -h -t {session_name}:0.1", shell=True)

    # Pane 2 (bottom right): Cartographer SLAM + RobotModel RViz2
    rviz_cfg = os.path.join(WORKSPACE_DIR, "src", "disaster_recovery", "config", "disaster_cartographer.rviz")
    carto_cmd = (
        f"source {ROS_SETUP_SCRIPT} && source {WS_SETUP_SCRIPT} && "
        f"export TURTLEBOT3_MODEL=burger && "
        f"{CARTOGRAPHER_LAUNCH} & "
        f"ros2 run rviz2 rviz2 -d {rviz_cfg}"
    )
    subprocess.call(f"tmux send-keys -t {session_name}:0.2 '{carto_cmd}' C-m", shell=True)

    # Select top pane for immediate keyboard control
    subprocess.call(f"tmux select-pane -t {session_name}:0.0", shell=True)

    log_ok(f"Tmux 세션 '{session_name}' 생성 완료. 대시보드에 연결합니다...")
    subprocess.call(f"tmux attach-session -t {session_name}", shell=True)


# ===============================================================================================
# Stop & Status Commands
# ===============================================================================================
def host_nodes_left():
    """No shell here: its command line would contain the pattern and count as a node."""
    return subprocess.run(["pgrep", "-f", HOST_NODES], stdout=subprocess.DEVNULL, check=False).returncode != 1


def stop_host_nodes():
    """End the nodes that this launcher starts on the PC. True when none is left."""
    subprocess.call("tmux kill-session -t disaster_station 2>/dev/null || true", shell=True)
    subprocess.run(["pkill", "-f", HOST_NODES], check=False)
    for _ in range(25):
        if not host_nodes_left():
            return True
        time.sleep(0.2)
    return False


def end_other_launchers():
    """A start.py in another window that is still starting would turn the robot on after this stop (#124)."""
    found = subprocess.run(["pgrep", "-f", LAUNCHER], stdout=subprocess.PIPE, text=True, check=False).stdout
    for pid in map(int, found.split()):
        if pid != os.getpid():
            try:
                os.kill(pid, signal.SIGTERM)
            except OSError:      # it has just ended, or it belongs to somebody else
                pass


def report_shutdown(robot_stopped, host_stopped):
    """Say that all is off only when it was checked. A robot that stays on starts to drive without the PC (#124).

    host_stopped: None when the PC was left on to keep the robot where it is.
    """
    if host_stopped is None:
        log_warn("PC 프로그램은 일부러 켜 두었습니다. 지금 끄면 켜져 있는 로봇이 3초 뒤 스스로 움직입니다.")
        log_warn("로봇을 직접 끈 뒤 start.py --stop을 다시 실행하세요. "
                 "로봇에 접속할 수 없지만 꺼진 것을 눈으로 확인했다면 start.py를 켠 창에서 Ctrl+C를 누르세요.")
    elif host_stopped:
        log_ok("PC에 남은 프로그램이 없는 것을 확인했습니다.")
    else:
        log_err("PC에 아직 실행 중인 프로그램이 있습니다. start.py --stop을 다시 실행하세요.")
    if not robot_stopped:
        print(f"""
{Colors.RED}{Colors.BOLD}⚠️  로봇이 아직 켜져 있을 수 있습니다! 꺼진 것을 확인하지 못했습니다.{Colors.RESET}
   켜져 있다면 PC 신호가 끊긴 지 3초 뒤 출발점으로 스스로 움직이기 시작합니다.
   다가가거나 들기 전에 로봇에서 직접 끄세요:
     {Colors.BOLD}{ROBOT_STOP_COMMAND}{Colors.RESET}
""")
    elif host_stopped:
        print(f"\n{Colors.GREEN}{Colors.BOLD}✅ 로봇과 PC가 모두 꺼진 것을 확인했습니다.{Colors.RESET}\n")


def stop_all_system(robot_ip=None, user=DEFAULT_ROBOT_USER, password=None):
    """End the robot first, then the PC: without the heartbeat of the PC the robot starts its return after 3 s.

    The PC stays on when a robot that answers may still run. One that does not answer has already lost the heartbeat.
    """
    print_banner()
    log_info("🛑 전체 재난구조로봇 시스템 종료 작업을 시작합니다...")

    end_other_launchers()
    mgr = RobotManager(target_ip=robot_ip, user=user)
    robot_stopped, robot_answers = False, True
    try:
        robot_answers = bool(mgr.detect_active_ip())
        if robot_answers and mgr.connect_ssh(password=password, allow_prompt=False):
            robot_stopped = mgr.stop_robot_onboard()
    except KeyboardInterrupt:
        log_warn("종료를 중단했습니다.")
    mgr.close()

    keep_host = robot_answers and not robot_stopped and host_nodes_left()
    host_stopped = None if keep_host else stop_host_nodes()
    report_shutdown(robot_stopped, host_stopped)
    return bool(robot_stopped and host_stopped)


def end_session(robot_mgr, pm):
    """After Ctrl+C or the end of the teleop. The heartbeat goes on until the question about the robot is answered.

    True when all has ended as asked for.
    """
    for number in (signal.SIGINT, signal.SIGTERM):      # another Ctrl+C means: leave the robot on
        signal.signal(number, signal.default_int_handler)
    robot_stopped = False
    as_asked = not robot_mgr.ssh_client
    try:
        if robot_mgr.ssh_client:
            print(f"\n{Colors.YELLOW}[?] 로봇도 함께 끄시겠습니까? 켜 두면 PC가 꺼진 뒤 스스로 복귀를 시작합니다. (y/N): "
                  f"{Colors.RESET}", end="", flush=True)
            if input().strip().lower() != "y":
                as_asked = True
            elif robot_mgr.stop_robot_onboard():
                robot_stopped = as_asked = True
            else:
                print(f"{Colors.RED}{Colors.BOLD}⚠️  로봇이 아직 켜져 있을 수 있습니다! PC 신호를 끊으면 3초 뒤 스스로 움직입니다.\n"
                      f"   로봇을 직접 끈 뒤 Enter를 누르세요. 그때까지 PC 신호를 유지합니다: {Colors.RESET}", end="", flush=True)
                input()
    except (EOFError, OSError, KeyboardInterrupt):      # OSError: the terminal is gone
        print()
    for number in (signal.SIGINT, signal.SIGTERM):      # the PC nodes end in any case
        signal.signal(number, signal.SIG_IGN)
    robot_mgr.close()
    host_stopped = pm.stop_all()
    report_shutdown(robot_stopped, host_stopped)
    return as_asked and host_stopped


def check_status(robot_ip=None, user=DEFAULT_ROBOT_USER, password=None):
    print_banner()
    PreFlightChecker.check_all()
    mgr = RobotManager(target_ip=robot_ip, user=user)
    ip = mgr.detect_active_ip()
    if ip:
        log_ok(f"로봇 감지: {ip}")
        if mgr.connect_ssh(password=password, allow_prompt=False):
            running = mgr.robot_nodes_left()
            if running is None:
                log_err("로봇 온보드 노드 상태를 확인하지 못했습니다. 켜져 있을 수 있습니다.")
            elif running:
                log_ok("로봇 온보드 노드 상태: [RUNNING] 실행 중인 프로그램이 있음")
            else:
                log_warn("로봇 온보드 노드 상태: [STOPPED] 중지 상태")
            mgr.close()
        else:
            log_info("로봇 SSH 공개키 무암호 인증 미등록 상태 (암호 입력 필요)")
    else:
        log_warn("로봇 통신 불가.")


def start_robot(robot_mgr, password):
    if not robot_mgr.detect_active_ip():
        log_warn("로봇이 감지되지 않았습니다. Host 관제 스테이션만 실행합니다.")
    elif robot_mgr.connect_ssh(password=password):
        robot_mgr.start_robot_onboard()
    else:
        log_warn("로봇 SSH 연결을 건너뛰고 Host 관제 스테이션을 계속 진행합니다.")


# ===============================================================================================
# Main Entry Point
# ===============================================================================================
def main():
    parser = argparse.ArgumentParser(description="Disaster Recovery TurtleBot3 Master Launcher")
    parser.add_argument("--tmux", action="store_true", help="Launch in tmux multi-pane dashboard mode")
    parser.add_argument("--host-only", action="store_true", help="Launch only Host PC nodes (skip robot remote SSH)")
    parser.add_argument("--robot-only", action="store_true", help="Launch only Robot onboard nodes via SSH")
    parser.add_argument("--no-cartographer", action="store_true", help="Disable Cartographer SLAM")
    parser.add_argument("--no-teleop", action="store_true", help="Disable foreground Teleop")
    parser.add_argument(
        "--legacy-teleop", action="store_true", help="Use traditional teleop_twist_keyboard instead of WASD")
    parser.add_argument("--web", action="store_true", help="Web screen instead of RViz and the keyboard teleop")
    parser.add_argument("--net", choices=list(ROBOT_ADDRESSES), help="How to reach the robot, without the question")
    parser.add_argument("--robot-ip", type=str, default=None, help="Target Robot IP address (e.g. 192.0.2.2)")
    parser.add_argument("--robot-user", type=str, default=DEFAULT_ROBOT_USER, help="Robot SSH username (TB3_ROBOT_USER or current user)")
    parser.add_argument("--robot-pass", type=str, default=None, help="Robot SSH password")
    parser.add_argument("--sim", action="store_true", help="Launch Gazebo simulation cockpit for odometry verification")
    parser.add_argument("--rviz", action="store_true", help="Launch only RViz2 visualizer")
    parser.add_argument("--stop", action="store_true", help="Stop all running host and robot processes")
    parser.add_argument("--status", action="store_true", help="Check system and network status")

    args = parser.parse_args()

    # Handle --sim
    if args.sim:
        sim_script = os.path.expanduser("~/sim.py")
        if os.path.exists(sim_script):
            sys.exit(subprocess.call(["python3", sim_script]))
        else:
            log_err(f"{sim_script}를 찾을 수 없습니다.")
            return

    # Handle --rviz
    if args.rviz:
        rviz_script = os.path.expanduser("~/rviz.py")
        if os.path.exists(rviz_script):
            subprocess.call(f"python3 {rviz_script}", shell=True)
        else:
            subprocess.call(f"bash -c 'source {ROS_SETUP_SCRIPT} && ros2 run rviz2 rviz2'", shell=True)
        return

    # Handle --stop
    if args.stop:
        sys.exit(0 if stop_all_system(args.robot_ip, args.robot_user, args.robot_pass) else 1)

    # Handle --status
    if args.status:
        check_status(args.robot_ip, args.robot_user, args.robot_pass)
        return

    print_banner()

    # Step 1: Pre-Flight Checks
    if not PreFlightChecker.check_all():
        log_err("사전 환경 점검 실패. 문제를 해결한 후 다시 실행해주세요.")
        sys.exit(1)

    try:
        address = choose_address(args)
    except (EOFError, KeyboardInterrupt):
        print()
        sys.exit(1)
    if not address and not args.host_only and not DEFAULT_ROBOT_CANDIDATE_IPS:
        parser.error("Specify --robot-ip, TB3_LAN_IP or TB3_TAILSCALE_IP")
    if address:
        use_connection(is_tailscale(address))
    robot_mgr = RobotManager(target_ip=address, user=args.robot_user)
    pm = HostProcessManager()

    # Ctrl+C or SIGTERM ends the session; the clean-up runs once, in the finally below
    def on_signal(signum, frame):
        log_warn("종료 신호(SIGINT/SIGTERM) 수신. 시스템을 정리합니다...")
        sys.exit(0)

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    leave_robot_on = False
    ended = True
    try:
        # Step 2 & 3: Robot Management
        if not args.host_only:
            start_robot(robot_mgr, args.robot_pass)
        # Step 4: Host Process Orchestration
        if args.robot_only:
            log_ok("로봇 온보드 노드 시작 완료 (--robot-only). 프로그램을 종료합니다.")
            leave_robot_on = True
        elif args.web:
            run_web_mode(pm)
        elif args.tmux:
            run_tmux_mode(robot_mgr, args)
        else:
            run_default_mode(robot_mgr, pm, args)
    except SystemExit:      # from on_signal
        pass
    finally:
        if leave_robot_on:
            robot_mgr.close()
        else:
            ended = end_session(robot_mgr, pm)
    sys.exit(0 if ended else 1)


if __name__ == "__main__":
    system_python = "/usr/bin/python3"      # that of ROS. The python of conda has no paramiko: the robot would stay off
    if not PARAMIKO_AVAILABLE and os.path.realpath(sys.executable) != os.path.realpath(system_python):
        os.execv(system_python, [system_python, os.path.abspath(__file__), *sys.argv[1:]])
    main()
