#!/usr/bin/env bash
#
# install-dsh.sh — DeepSeek Harness (dsh) 一键安装脚本
#
# 做的事：
#   1. 装 apt 依赖（curl / ca-certificates / gnupg / build-essential / python3 / bubblewrap）
#   2. 装 Node.js >= 24.9.0（系统级走 NodeSource 源；用户级走官方 tarball）
#   3. 全局安装 @deepseek-ai/dsh
#   4. 验证 dsh --version / --help，可选起一次 web 做冒烟测试
#   5. 把标定 / 抓取两个 skill 克隆到 <仓库根>/.dsh/skills/（DSH 的项目级 skill 目录）
#
# 用法：
#   ./install-dsh.sh                     # 系统级安装（需要 sudo），推荐
#   ./install-dsh.sh --user              # 用户级安装，不需要 sudo
#   ./install-dsh.sh --version 0.2.2-rc.5    # 锁定 dsh 版本
#   ./install-dsh.sh --registry https://registry.npmmirror.com   # 换 npm 镜像
#   ./install-dsh.sh --verify-web        # 额外做一次 web 服务冒烟测试
#   ./install-dsh.sh --dry-run           # 只打印将要执行的命令
#   ./install-dsh.sh --no-skills         # 不安装标定/抓取 skill
#   ./install-dsh.sh --skills-dir DIR    # 把 skill 复制到 DIR（如 ~/.dsh/skills）
#
# 退出码：0 成功 / 1 失败

set -Eeuo pipefail

SCRIPT_VERSION="1.0"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ------------------------------------------------------------------ 默认参数
DSH_PKG="@deepseek-ai/dsh"
DSH_VERSION="latest"
NODE_MIN="24.9.0"
NODE_VERSION="24.23.0"                       # 仅用户级安装用（系统级走 NodeSource 的 24.x）
NODE_SHA256="2fc22187ff0f84142061112bb34fa8e1f5161172f0735b8aa98ba45917fa2369"
NODE_MIRROR="https://mirrors.ustc.edu.cn/node"           # 中科大（默认）
NODE_MIRROR_FALLBACK="https://npmmirror.com/mirrors/node" # 中科大不可用时回退
REGISTRY="https://npmreg.proxy.ustclug.org/"        # 中科大 npm 代理（默认）
REGISTRY_FALLBACK="https://registry.npmmirror.com"
MODE="system"
SUDO_PW="${DSH_SUDO_PASSWORD:-}"
VERIFY_WEB=0
WEB_PORT=3080
SKIP_SKILLS=0
SKILLS_DIR=""
DRY=0
FORCE=0
LOG="/tmp/dsh-install-$(date +%Y%m%d-%H%M%S).log"

# ------------------------------------------------------------------ 输出样式
if [ -t 1 ]; then
  C_OK=$'\033[32m'; C_WARN=$'\033[33m'; C_ERR=$'\033[31m'; C_STEP=$'\033[36m'; C_OFF=$'\033[0m'
else
  C_OK=""; C_WARN=""; C_ERR=""; C_STEP=""; C_OFF=""
fi

log()   { printf '%s\n' "$*"; }
ok()    { printf '%s[ OK ]%s %s\n' "$C_OK" "$C_OFF" "$*"; }
warn()  { printf '%s[WARN]%s %s\n' "$C_WARN" "$C_OFF" "$*" >&2; }
die()   { printf '%s[FAIL]%s %s\n' "$C_ERR" "$C_OFF" "$*" >&2; printf '完整日志：%s\n' "$LOG" >&2; exit 1; }
step()  { printf '\n%s==> %s%s\n' "$C_STEP" "$*" "$C_OFF"; }
hr()    { printf '%s\n' "------------------------------------------------------------"; }

trap 'rc=$?; if [ "$rc" -ne 0 ]; then printf "\n%s[FAIL]%s 安装中断（退出码 %s）。完整日志：%s\n" "$C_ERR" "$C_OFF" "$rc" "$LOG" >&2; fi' EXIT

# ------------------------------------------------------------------ 帮助
usage() {
  sed -n '2,19p' "$0" | sed 's/^# \{0,1\}//'
  cat <<'EOF'

可选参数：
  --user                     用户级安装到 ~/.local（无需 sudo）
  --version <ver>            dsh 版本，默认 latest
  --node <ver>               用户级安装使用的 Node 版本，默认 24.23.0
  --registry <url>           npm registry（默认中科大 https://npmreg.proxy.ustclug.org/）
  --node-mirror <url>        Node tarball 镜像（默认中科大 https://mirrors.ustc.edu.cn/node）
  --sudo-password <pwd>      sudo 密码（非交互环境用；也可用环境变量 DSH_SUDO_PASSWORD）
  --verify-web               安装后启动一次 dsh web 做冒烟测试
  --port <n>                 --verify-web 使用的端口，默认 3080
  --force                    即使已满足条件也重新安装
  --dry-run                  只打印命令，不执行
  -h, --help                 显示本帮助
EOF
}

# ------------------------------------------------------------------ 参数解析
while [ $# -gt 0 ]; do
  case "$1" in
    --user)            MODE="user" ;;
    --version)         DSH_VERSION="${2:?--version 需要参数}"; shift ;;
    --node)            NODE_VERSION="${2:?--node 需要参数}"; shift ;;
    --registry)        REGISTRY="${2:?--registry 需要参数}"; shift ;;
    --node-mirror)     NODE_MIRROR="${2:?--node-mirror 需要参数}"; shift ;;
    --sudo-password)   SUDO_PW="${2:?--sudo-password 需要参数}"; shift ;;
    --verify-web)      VERIFY_WEB=1 ;;
    --no-skills)       SKIP_SKILLS=1 ;;
    --skills-dir)      SKILLS_DIR="${2:?--skills-dir 需要参数}"; shift ;;
    --port)            WEB_PORT="${2:?--port 需要参数}"; shift ;;
    --force)           FORCE=1 ;;
    --dry-run)         DRY=1 ;;
    -h|--help)         usage; exit 0 ;;
    *)                 die "未知参数：$1（用 --help 查看用法）" ;;
  esac
  shift
done

# ------------------------------------------------------------------ 通用工具
run() {                       # 普通命令
  if [ "$DRY" = 1 ]; then log "[dry-run] $*"; return 0; fi
  "$@" || { printf '%s[FAIL]%s 命令失败：%s\n' "$C_ERR" "$C_OFF" "$*" >&2; return 1; }
}

try_run() {                   # 同 run，但失败时不打 [FAIL]（调用方自己给提示）
  if [ "$DRY" = 1 ]; then log "[dry-run] $*"; return 0; fi
  "$@"
}

try_root() {                  # 同 as_root，但失败时不打 [FAIL]
  if [ "$(id -u)" -eq 0 ]; then
    try_run "$@"
  elif [ -n "$SUDO_PW" ]; then
    if [ "$DRY" = 1 ]; then log "[dry-run] sudo $*"; return 0; fi
    printf '%s\n' "$SUDO_PW" | sudo -S -p '' "$@"
  else
    try_run sudo "$@"
  fi
}

as_root() {                   # 需要 root 的命令
  if [ "$(id -u)" -eq 0 ]; then
    run "$@"
  elif [ -n "$SUDO_PW" ]; then
    if [ "$DRY" = 1 ]; then log "[dry-run] sudo $*"; return 0; fi
    printf '%s\n' "$SUDO_PW" | sudo -S -p '' "$@"
  else
    run sudo "$@"
  fi
}

version_ge() {                # $1 >= $2 ?
  [ "$(printf '%s\n%s\n' "$2" "$1" | sort -V | head -n1)" = "$2" ]
}

node_version() { node -v 2>/dev/null | sed 's/^v//'; }

node_ok() {
  command -v node >/dev/null 2>&1 || return 1
  local v; v="$(node_version)" || return 1
  [ -n "$v" ] && version_ge "$v" "$NODE_MIN"
}

detect_os() {
  [ -r /etc/os-release ] || die "读不到 /etc/os-release，无法识别发行版"
  # shellcheck disable=SC1091
  . /etc/os-release
  OS_PRETTY="${PRETTY_NAME:-unknown}"
  OS_ID="${ID:-}"
  OS_LIKE="${ID_LIKE:-}"
  case "$OS_ID $OS_LIKE" in
    *debian*|*ubuntu*) OS_FAMILY="debian" ;;
    *rhel*|*fedora*|*centos*|*rocky*|*alma*) OS_FAMILY="rhel" ;;
    *) OS_FAMILY="unknown" ;;
  esac
}

arch_tag() {
  case "$(uname -m)" in
    x86_64)        echo "x64" ;;
    aarch64|arm64) echo "arm64" ;;
    *) die "不支持的 CPU 架构：$(uname -m)" ;;
  esac
}

# ------------------------------------------------------------------ 1. 依赖
install_deps() {
  step "1/5 检查/安装系统依赖"

  local need c missing=()
  for c in curl tar xz sha256sum; do
    command -v "$c" >/dev/null 2>&1 || missing+=("$c")
  done
  if [ "${#missing[@]}" -gt 0 ]; then
    die "缺少基础命令：${missing[*]}。请先执行：sudo apt install -y curl xz-utils coreutils"
  fi

  if [ "$MODE" = "user" ]; then
    log "用户级模式：不安装系统软件包（也不需要 sudo）。"
    log "若之后需要编译原生模块 / 启用沙箱，请手动执行："
    log "  sudo apt install -y curl ca-certificates gnupg build-essential python3 bubblewrap"
    command -v bwrap >/dev/null 2>&1 || warn "未找到 bwrap（bubblewrap），dsh 的 Linux 沙箱会降级"
    command -v g++   >/dev/null 2>&1 || warn "未找到 g++，若 npm 需现场编译原生模块会失败"
    ok "基础命令齐全（curl / tar / xz / sha256sum）"
    return 0
  fi

  if [ "$OS_FAMILY" = "debian" ]; then
    log "将执行："
    log "  sudo apt install -y curl ca-certificates gnupg build-essential python3 bubblewrap"
    hr
    as_root env DEBIAN_FRONTEND=noninteractive apt-get update
    as_root env DEBIAN_FRONTEND=noninteractive apt-get install -y \
      curl ca-certificates gnupg build-essential python3 bubblewrap
  elif [ "$OS_FAMILY" = "rhel" ]; then
    log "将执行："
    log "  sudo dnf install -y curl ca-certificates gnupg2 make gcc-c++ python3 bubblewrap"
    hr
    as_root dnf install -y curl ca-certificates gnupg2 make gcc-c++ python3 bubblewrap
  else
    warn "未识别的发行版（$OS_PRETTY），跳过依赖安装；请自行确保有 curl / tar / xz"
  fi
  ok "依赖就绪"
}

# ------------------------------------------------------------------ 2. Node
install_node_system() {
  step "2/5 准备 Node.js >= $NODE_MIN（系统级）"
  if node_ok && [ "$FORCE" != 1 ]; then
    ok "已满足：node $(node_version) / npm $(npm -v 2>/dev/null || echo '?')"
    return 0
  fi
  if command -v node >/dev/null 2>&1; then
    warn "当前 node $(node_version) 低于 $NODE_MIN，将升级"
  fi

  [ "$OS_FAMILY" = "unknown" ] && die "系统级安装只支持 apt / dnf，请改用 --user"

  local setup="/tmp/nodesource-setup-24.sh"
  log "下载 NodeSource 24.x 源脚本并执行"
  run curl -fsSL -o "$setup" "https://deb.nodesource.com/setup_24.x"
  as_root bash "$setup"
  if [ "$OS_FAMILY" = "debian" ]; then
    as_root env DEBIAN_FRONTEND=noninteractive apt-get install -y nodejs
  else
    as_root dnf install -y nodejs
  fi
  hash -r
  if [ "$DRY" = 1 ]; then
    ok "Node 安装步骤已打印（dry-run，未真正执行）"
    return 0
  fi
  node_ok || die "Node 安装后版本仍不满足（$(node_version 2>/dev/null || echo 无)），请检查 NodeSource 源"
  ok "node $(node_version) / npm $(npm -v)"
}

install_node_user() {
  step "2/5 准备 Node.js >= $NODE_MIN（用户级，装到 ~/.local）"
  # 用户级安装后 node/npm/dsh 都在 ~/.local/bin，先让它优先生效
  export PATH="$HOME/.local/bin:$PATH"
  if node_ok && [ "$FORCE" != 1 ] && [[ "$(command -v node)" == "$HOME/.local/bin/node" ]]; then
    ok "已满足：node $(node_version)"
    return 0
  fi

  local arch opt src pkg
  arch="$(arch_tag)"
  opt="$HOME/.local/opt"; src="$HOME/.local/src"
  pkg="node-v${NODE_VERSION}-linux-${arch}"
  run mkdir -p "$opt" "$src" "$HOME/.local/bin"
  [ "$DRY" = 1 ] || cd "$src"

  log "下载 ${pkg}.tar.xz"
  local -a cf=(-fL --retry 3)
  if [ -t 1 ]; then cf+=(--progress-bar); else cf+=(-sS); fi
  local -a mirrors=("$NODE_MIRROR")
  [ "$NODE_MIRROR" != "$NODE_MIRROR_FALLBACK" ] && mirrors+=("$NODE_MIRROR_FALLBACK" "https://nodejs.org/dist")
  local m ok_dl=0
  for m in "${mirrors[@]}"; do
    log "  尝试：$m"
    if [ "$DRY" = 1 ]; then
      log "[dry-run] curl ${cf[*]} -o ${pkg}.tar.xz ${m}/v${NODE_VERSION}/${pkg}.tar.xz"
      ok_dl=1; break
    fi
    if curl "${cf[@]}" -o "${pkg}.tar.xz" "${m}/v${NODE_VERSION}/${pkg}.tar.xz"; then
      ok_dl=1; NODE_MIRROR="$m"; break
    fi
    warn "  $m 不可用，换下一个"
  done
  [ "$ok_dl" = 1 ] || die "Node 下载失败（中科大 / npmmirror / 官方 都不可用）"

  if [ "$arch" = "x64" ] && [ "$NODE_VERSION" = "24.23.0" ]; then
    if [ "$DRY" != 1 ]; then
      echo "${NODE_SHA256}  ${pkg}.tar.xz" | sha256sum -c - || die "Node 包校验失败"
    fi
  else
    warn "跳过 sha256 校验：请自行比对 ${NODE_MIRROR}/v${NODE_VERSION}/SHASUMS256.txt"
  fi

  run tar -xJf "${pkg}.tar.xz" -C "$opt"
  run ln -sfn "$opt/${pkg}" "$opt/node"
  for b in node npm npx corepack; do
    run ln -sfn "$opt/node/bin/$b" "$HOME/.local/bin/$b"
  done
  hash -r

  case ":$PATH:" in
    *":$HOME/.local/bin:"*) ;;
    *) warn "~/.local/bin 不在 PATH，请执行：echo 'export PATH=\"\$HOME/.local/bin:\$PATH\"' >> ~/.bashrc" ;;
  esac

  [ "$DRY" = 1 ] || node_ok || die "Node 安装后版本不满足（$(node_version 2>/dev/null || echo 无)）"
  ok "node $(node_version 2>/dev/null || echo "(dry-run)")"
}

# ------------------------------------------------------------------ 3. dsh
install_dsh() {
  step "3/5 安装 $DSH_PKG@$DSH_VERSION"
  local spec="$DSH_PKG@$DSH_VERSION"
  local -a flags=(--engine-strict --no-fund --no-audit)
  local -a allow=(--allow-scripts=@deepseek-ai/dsh-subprocess-local,koffi,node-pty,protobufjs)
  [ -n "$REGISTRY" ] && flags+=(--registry="$REGISTRY")

  # 回退用的参数：去掉原 registry，换成 fallback
  local -a retry_r=()
  for f in "${flags[@]}"; do [[ "$f" == --registry=* ]] || retry_r+=("$f"); done
  [[ -n "$REGISTRY" ]] && retry_r+=(--registry="$REGISTRY_FALLBACK")

  local -a base=(npm install -g "$spec")
  local -a cmd1=("${base[@]}" "${flags[@]}" "${allow[@]}")
  local -a cmd2=("${base[@]}" "${retry_r[@]}" "${allow[@]}")
  local -a cmd3=("${base[@]}" "${retry_r[@]}")

  local rc=0
  log "registry : ${REGISTRY:-npm 默认}"
  log ">=1: npm install -g $spec ${flags[*]} ${allow[*]}"
  if [ "$MODE" = "system" ]; then try_root "${cmd1[@]}" || rc=$?; else try_run "${cmd1[@]}" || rc=$?; fi

  # registry 不可用（如中科大 npm 代理连不上）→ 换 npmmirror 重试（首次失败只告警，不算错）
  if [ "$rc" -ne 0 ] && [ -n "$REGISTRY" ]; then
    warn "registry 不可用（见上方 npm 报错），将回退 $REGISTRY_FALLBACK 重试"
    rc=0
    if [ "$MODE" = "system" ]; then try_root "${cmd2[@]}" || rc=$?; else try_run "${cmd2[@]}" || rc=$?; fi
  fi

  # 仍失败：可能是旧版 npm 不认识 --allow-scripts —— 去掉它再试（保持同一个 registry）
  if [ "$rc" -ne 0 ]; then
    warn "--allow-scripts 可能不被当前 npm 支持，或网络仍不通 —— 去掉该参数再试（registry 不变）"
    rc=0
    if [ "$MODE" = "system" ]; then try_root "${cmd3[@]}" || rc=$?; else try_run "${cmd3[@]}" || rc=$?; fi
  fi

  if [ "$rc" -ne 0 ]; then
    die "npm 安装 $spec 失败（已尝试 ${REGISTRY:-默认}、$REGISTRY_FALLBACK，并去掉 --allow-scripts）。
  常见原因：网络/代理不通、npm 源被限制。
  排查：npm config get registry ; npm view $DSH_PKG version
  完整日志：$LOG"
  fi

  hash -r
  if [ "$DRY" = 1 ]; then
    ok "dsh 安装步骤已打印（dry-run，未真正执行）"
    return 0
  fi
  if ! command -v dsh >/dev/null 2>&1; then
    local gbin; gbin="$(npm prefix -g 2>/dev/null)/bin"
    log "dsh 不在 PATH，建立软链 -> $gbin/dsh"
    if [ "$MODE" = "system" ]; then
      as_root ln -sfn "$gbin/dsh" /usr/local/bin/dsh
    else
      run ln -sfn "$gbin/dsh" "$HOME/.local/bin/dsh"
    fi
    hash -r
  fi

  ok "dsh 安装完成：$(command -v dsh 2>/dev/null || echo "$(npm prefix -g)/bin/dsh")"
}

# ------------------------------------------------------------------ 4. 验证
verify() {
  step "4/5 验证"
  if [ "$DRY" = 1 ]; then log "[dry-run] dsh --version && dsh --help"; return 0; fi

  local ver
  ver="$(dsh --version 2>&1)" || die "dsh --version 执行失败：$ver"
  ok "dsh --version => $ver"

  dsh --help >/dev/null 2>&1 || die "dsh --help 执行失败"
  ok "dsh --help 正常"

  if [ "$VERIFY_WEB" = 1 ]; then
    local out; out="$(mktemp /tmp/dsh-web-XXXXXX.log)"
    log "启动 dsh web --no-open --port $WEB_PORT 做冒烟测试 ..."
    setsid nohup dsh web --no-open --port "$WEB_PORT" >"$out" 2>&1 &
    local pid=$! i token code_open code_auth
    for i in $(seq 1 60); do grep -q 'token=' "$out" 2>/dev/null && break; sleep 1; done
    token="$(grep -o 'token=[A-Za-z0-9_-]*' "$out" 2>/dev/null | head -n1 | cut -d= -f2 || true)"
    if [ -z "$token" ]; then
      cat "$out" >&2 || true
      kill -- "-$pid" 2>/dev/null || true
      die "dsh web 未能启动（60s 内无 token），日志：$out"
    fi
    code_open="$(curl -s -o /dev/null -w '%{http_code}' --max-time 5 "http://127.0.0.1:$WEB_PORT/" || echo 000)"
    code_auth="$(curl -s -o /dev/null -w '%{http_code}' --max-time 5 "http://127.0.0.1:$WEB_PORT/?token=$token" || echo 000)"
    kill -- "-$pid" 2>/dev/null || true
    sleep 1
    [ "$code_open" = "401" ] || warn "无 token 访问返回 $code_open（预期 401）"
    [ "$code_auth" = "303" ] || warn "带 token 访问返回 $code_auth（预期 303）"
    if [ "$code_open" = "401" ] && [ "$code_auth" = "303" ]; then
      ok "dsh web 冒烟测试通过（401 / 303），已在测试后关闭"
    else
      warn "dsh web 冒烟测试结果异常，日志：$out"
    fi
  fi
}

# ------------------------------------------------------------------ 5. skills
# 随包 skill 在 lite_ws/.dsh/skills（入库）。默认不向仓库根复制；
# 需要 DSH 识别时用 --skills-dir "<仓库根>/.dsh/skills" 或 ~/.dsh/skills。
find_project_root() {
  local d
  for d in "$SCRIPT_DIR/.." "$PWD"; do
    [ -n "$d" ] || continue
    if [ -d "$d/.git" ]; then (cd "$d" && pwd); return 0; fi
  done
  for d in "$SCRIPT_DIR/.." "$PWD"; do
    [ -n "$d" ] || continue
    if [ -d "$d/lite_ws" ]; then (cd "$d" && pwd); return 0; fi
  done
  return 1
}

install_skills() {
  step "5/5 标定/抓取 skill"
  if [ "$SKIP_SKILLS" = 1 ]; then
    log "已按 --no-skills 跳过"
    return 0
  fi

  local project src
  if ! project="$(find_project_root)"; then
    warn "找不到项目根（脚本不在仓库 tools/ 下）"
    return 0
  fi
  src="$project/lite_ws/.dsh/skills"

  if [ ! -d "$src" ]; then
    warn "找不到随包 skill 目录：$src"
    return 0
  fi

  local names
  names="$(find "$src" -maxdepth 1 -mindepth 1 -type d -printf '%f\n' 2>/dev/null | sort | tr '\n' ' ')"
  log "随包 skill : $src"
  log "内容       : ${names:-（空）}"

  if [ -z "$SKILLS_DIR" ]; then
    log "未指定 --skills-dir：不复制（DSH 读取 <项目根>/.dsh/skills）"
    log "需要 DSH 识别时：--skills-dir \"$project/.dsh/skills\" 或 --skills-dir ~/.dsh/skills"
    return 0
  fi

  log "复制到     : $SKILLS_DIR"
  [ "$DRY" = 1 ] || mkdir -p "$SKILLS_DIR"
  local d name
  for d in "$src"/*/; do
    [ -d "$d" ] || continue
    name="$(basename "${d%/}")"
    if [ "$DRY" = 1 ]; then
      log "[dry-run] cp -a ${d%/} $SKILLS_DIR/$name"
      continue
    fi
    rm -rf "$SKILLS_DIR/$name"
    cp -a "${d%/}" "$SKILLS_DIR/$name" && ok "$name -> $SKILLS_DIR/$name" \
      || warn "复制 $name 失败"
  done
}

# ------------------------------------------------------------------ 收尾
summary() {
  hr
  ok "全部完成（脚本 v$SCRIPT_VERSION，日志 $LOG）"
  cat <<EOF

安装信息
  方式      : $MODE（$([ "$MODE" = system ] && echo "装到 /usr，所有用户可用" || echo "装到 ~/.local")）
  发行版    : $OS_PRETTY ($(uname -m))
  node      : $(command -v node 2>/dev/null || echo '?')  $(node_version 2>/dev/null || echo '?')
  npm       : $(npm -v 2>/dev/null || echo '?')
  dsh       : $(command -v dsh 2>/dev/null || echo '?')  $(dsh --version 2>/dev/null || echo '?')
  数据目录  : ~/.dsh/
  skills    : $([ "$SKIP_SKILLS" = 1 ] && echo "已跳过（--no-skills）" || echo "${SKILLS_DIR:-$(find_project_root 2>/dev/null || echo '?')/.dsh/skills}")

本次用到的 apt 依赖（可直接抄走）
  sudo apt install -y curl ca-certificates gnupg build-essential python3 bubblewrap

下一步
  1) 配 API Key：export DEEPSEEK_API_KEY=sk-...   （或 dsh web 后在 Models 页填写）
  2) 启动：cd <你的项目目录> && dsh web --no-open
  3) 首次启动会自动创建 ~/.dsh/profiles 与凭据文件（权限 600）
EOF
}

# ------------------------------------------------------------------ 主流程
main() {
  exec > >(tee -a "$LOG") 2>&1

  step "0/5 环境检查"
  detect_os
  log "脚本版本 : v$SCRIPT_VERSION"
  log "操作系统 : $OS_PRETTY (包管理器族：$OS_FAMILY)"
  log "CPU 架构 : $(uname -m) -> $(arch_tag)"
  log "安装方式 : $MODE"
  log "dsh 版本 : $DSH_VERSION"
  [ -n "$REGISTRY" ] && log "registry : $REGISTRY"
  [ -n "$SUDO_PW" ] && warn "使用了 --sudo-password / DSH_SUDO_PASSWORD（会出现在进程环境里，注意安全）"
  [ "$DRY" = 1 ] && warn "dry-run 模式：只打印命令，不实际执行"

  command -v curl >/dev/null 2>&1 || warn "未找到 curl，依赖安装步骤会补上"

  install_deps
  if [ "$MODE" = "system" ]; then install_node_system; else install_node_user; fi
  install_dsh
  verify
  install_skills
  summary
}

main "$@"
