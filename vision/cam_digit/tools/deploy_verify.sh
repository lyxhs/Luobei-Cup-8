#!/bin/bash
# 相机到手后的一条命令验收：部署代码与模型 -> 重启 -> 体检 -> 可选评测
#
# 在 WSL 里跑（需要 sshpass）：
#   bash deploy_verify.sh              # 只部署 + 体检
#   bash deploy_verify.sh --full       # 再加上 355 张分类评测和检测体检
#
# 可覆盖的变量：
#   HOST=10.182.89.1  PORT=8080  MODEL_DIR=335236  PASS=root  bash deploy_verify.sh

set -u

HOST="${HOST:-10.182.89.1}"
PORT="${PORT:-8080}"
PASS="${PASS:-root}"
MODEL_DIR="${MODEL_DIR:-335236}"
FULL=0
[ "${1:-}" = "--full" ] && FULL=1

HERE="$(cd "$(dirname "$0")/.." && pwd)"
SSHO="-o ConnectTimeout=6 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null"
SSH="sshpass -p $PASS ssh $SSHO"
SCP="sshpass -p $PASS scp $SSHO"
R() { $SSH root@"$HOST" "$@"; }

ok=0
bad=0
say() { printf '%s\n' "$*"; }
pass() { ok=$((ok + 1)); say "  [OK]   $*"; }
fail() { bad=$((bad + 1)); say "  [FAIL] $*"; }

say "== 1/6 连通性"
if ping -c 1 -W 2 "$HOST" >/dev/null 2>&1; then pass "ping $HOST"; else fail "ping 不通（网线/网卡/相机没上电）"; fi
if R 'echo alive' >/dev/null 2>&1; then pass "ssh 可登录"; else fail "ssh 登不上（密码或 IP 不对）"; say "后续步骤跳过"; exit 1; fi

say "== 2/6 停掉旧服务（SIGTERM，不要 -9）"
R 'for p in /proc/[0-9]*; do c=$(cat $p/cmdline 2>/dev/null | tr "\0" " "); case "$c" in *web_test.py*) kill -TERM ${p#/proc/};; esac; done; sleep 3; echo stopped'

say "== 3/6 传文件"
cd "$HERE" || exit 1
for f in web_test.py signlock.py decide.py detbox.py serial6.py; do
  if $SCP -q "$f" root@"$HOST":/root/"$f"; then pass "$f"; else fail "$f"; fi
done
$SCP -q -r "models/$MODEL_DIR" root@"$HOST":/root/models/ && pass "models/$MODEL_DIR" || fail "models/$MODEL_DIR"
for f in tools/eval_cls.py tools/probe_det.py; do
  $SCP -q "$f" root@"$HOST":/root/ && pass "$(basename "$f")" || fail "$(basename "$f")"
done

say "== 4/6 启动并等健康检查"
R "cd /root && MODEL=/root/models/$MODEL_DIR/model_$MODEL_DIR.mud nohup python3 web_test.py >/tmp/wt.log 2>&1 &"
for i in $(seq 1 20); do
  sleep 1
  if R "wget -q -O- --timeout=3 http://127.0.0.1:$PORT/ 2>/dev/null | head -c 20" | grep -qi html; then
    pass "服务已起来（${i}s）"
    break
  fi
  [ "$i" = 20 ] && fail "20 秒内没起来，看 /tmp/wt.log"
done
R 'tail -5 /tmp/wt.log' | sed 's/^/    /'

say "== 5/6 连拍三张"
for i in 1 2 3; do
  out=$(R "wget -q -O- --timeout=15 http://127.0.0.1:$PORT/capture" 2>/dev/null)
  case "$out" in
    *digit*) pass "第 $i 张: $(printf '%s' "$out" | cut -c1-110)" ;;
    *) fail "第 $i 张: ${out:-无响应}" ;;
  esac
done

if [ "$FULL" = 1 ]; then
  say "== 6/6 评测（会比较慢）"
  EVALSRC="${EVALSRC:-$HERE/eval_set}"
  if ! R 'test -d /root/eval_set' >/dev/null 2>&1; then
    if [ -d "$EVALSRC" ]; then
      say "-- 相机上没有评测集，正在上传 $EVALSRC"
      if tar cf - -C "$EVALSRC" . 2>/dev/null | $SSH root@"$HOST" 'mkdir -p /root/eval_set && tar xf - -C /root/eval_set'; then
        pass "评测集已上传（$(find "$EVALSRC" -type f | wc -l) 张）"
      else
        fail "评测集上传失败"
      fi
    else
      fail "本地也没有评测集（$EVALSRC），跳过"
    fi
  else
    pass "相机上已有 /root/eval_set"
  fi
  if R 'test -d /root/eval_set' >/dev/null 2>&1; then
    say "-- 分类评测"
    R 'cd /root && MODEL=/root/models/'"$MODEL_DIR"'/model_'"$MODEL_DIR"'.mud python3 eval_cls.py /root/eval_set' 2>&1 | sed 's/^/    /'
  fi
fi

say ""
say "== 结果：通过 $ok 项，失败 $bad 项"
[ "$bad" = 0 ] && say "全部通过。接着手动看一眼现场帧：浏览器 http://$HOST:$PORT/" || say "有失败项，按上面的 [FAIL] 逐条查"
