#!/usr/bin/env bash
# 클라우드 K9 분석 시스템 한 번에 다시 깔기 (작업 공간이 비었을 때·30일마다).  사용: bash cloud_setup.sh
# 이미 있는 것은 건너뜀(중복 설치 안 함). 원본 로그는 받기만 하고 고치지 않음.
set -u
H=/home/claude; B=$H/K9_Cloud; SRC=$H/k9v1
echo "[1/5] 파이썬 분석 엔진"
need=""; for m in numpy pandas scipy sklearn matplotlib plotly polars pyarrow duckdb optuna pytest ruff mypy coverage capnp zstandard zmq av; do python3 -c "import $m" 2>/dev/null || need="$need $m"; done
if [ -n "$need" ]; then
  pip install -q --break-system-packages numpy pandas scipy scikit-learn matplotlib plotly polars pyarrow duckdb optuna pytest pytest-timeout pytest-cov ruff mypy coverage pycapnp zstandard pyzmq av 2>&1 | grep -v WARNING | tail -2
fi
echo "[2/5] 소스 k9-1.0.0"
if [ ! -e $SRC/.git ]; then git clone -q --filter=blob:limit=5m -b k9-1.0.0 https://github.com/lovesbank/openpilot $SRC && (cd $SRC && git remote rename origin k9); fi
(cd $SRC && git checkout -q k9-1.0.0 && git pull -q k9 k9-1.0.0; git log -1 --format='  %h %s')
echo "[3/5] 실행기·폴더"
mkdir -p $B/DRIVING_LOGS/ORIGINAL $B/LOG_ANALYSIS $B/PARAMETER_OPTIMIZATION
cat > $B/k9.sh <<'EOS'
#!/usr/bin/env bash
B=/home/claude/K9_Cloud; SRC=/home/claude/k9v1; export K9_BASE=$B OP_ROOT=$SRC
case "$1" in
  sync) mkdir -p $B/DRIVING_LOGS/ORIGINAL; n=0
    for rid in $(gh api "repos/lovesbank/K9-Claude-Development/releases?per_page=100" --paginate -q '.[] | select(.tag_name=="drivelogs" or (.tag_name|startswith("logarchive-"))) | .id'); do   # 받은편지함 drivelogs + 보관 logarchive-NN(12-20)
    for a in $(gh api "repos/lovesbank/K9-Claude-Development/releases/$rid/assets?per_page=100" --paginate -q '.[] | select(.state=="uploaded") | "\(.id)|\(.name)"'); do
      id=${a%%|*}; nm=${a#*|}; [ -e "$B/DRIVING_LOGS/ORIGINAL/$nm" ] && continue
      gh api -H "Accept: application/octet-stream" repos/lovesbank/K9-Claude-Development/releases/assets/$id > "$B/DRIVING_LOGS/ORIGINAL/$nm.part" && mv "$B/DRIVING_LOGS/ORIGINAL/$nm.part" "$B/DRIVING_LOGS/ORIGINAL/$nm" && n=$((n+1))
    done; done; echo "새로 받은 파일 $n개";;
  update) cd $SRC && git checkout -q k9-1.0.0 && git pull -q k9 k9-1.0.0 && git log -1 --format='소스 %h %s';;
  table|anomaly|frame|optimize|can|plot|stats) exec python3 $SRC/tools/k9lab/k9extra.py "$@";;
  check) shift; exec python3 $SRC/tools/k9lab/k9check.py check "$@";;
  backup) D=$(date +%Y%m%d); O=/mnt/user-data/outputs; mkdir -p $O
    # 12-20 진욱님 절대 규칙: 깃허브에 지워도 용량이 남는 방식(커밋)으로 자료를 올리지 않는다. 묶음만 만들고, 노트북 ANALYSIS_UPLOAD 폴더로 보내면 노트북이 릴리스 analysis-results에 올림
    (cd /home/claude && tar --exclude='*.npz' -czf $O/k9cloud-work-$D.tar.gz K9_Cloud/k9.sh K9_Cloud/LOG_ANALYSIS K9_Cloud/PARAMETER_OPTIMIZATION xcheck 2>/dev/null) && echo "묶음 $O/k9cloud-work-$D.tar.gz → 노트북 D:\\K9_LogAnalysis\\ANALYSIS_UPLOAD 로 보낼 것(깃허브 커밋 금지)";;
  *) exec python3 $SRC/tools/k9lab/k9lab.py "$@";;
esac
EOS
chmod +x $B/k9.sh
S=$H/K9_Development_System; mkdir -p $S/K9_Log_Analyzer $S/K9_Optimization $S/K9_Validation/reports $S/K9_Documentation
ln -sfn $SRC $S/K9_Source; ln -sfn $B/DRIVING_LOGS/ORIGINAL $S/K9_Log_Analyzer/logs; ln -sfn $B/LOG_ANALYSIS/K9LAB $S/K9_Log_Analyzer/analysis
ln -sfn $SRC/tools/k9lab $S/K9_Log_Analyzer/scripts; ln -sfn $B/PARAMETER_OPTIMIZATION $S/K9_Optimization/optuna; ln -sfn $SRC/.claude/agents $S/K9_AI_Agents
echo "[4/5] 로그·작업 되살리기(릴리스 logarchive·analysis-results, 예전 cloud-logs는 읽기만) + 새 로그 받기"
if [ ! -e $H/k9restore/logs/.git ]; then git clone -q --depth 1 -b cloud-logs https://github.com/lovesbank/K9-Claude-Development $H/k9restore/logs; fi
for f in $H/k9restore/logs/ORIGINAL/*; do [ -e "$B/DRIVING_LOGS/ORIGINAL/$(basename $f)" ] || ln -s "$f" $B/DRIVING_LOGS/ORIGINAL/; done
if [ ! -e $B/LOG_ANALYSIS/K9LAB ]; then   # 분석 결과는 릴리스 analysis-results(노트북이 올림)에서, 없으면 예전 cloud-backup 브랜치에서(읽기만)
  mkdir -p $H/k9restore/work
  a=$(gh api "repos/lovesbank/K9-Claude-Development/releases/tags/analysis-results" -q '[.assets[] | select(.state=="uploaded")] | sort_by(.name) | last | "\(.id)|\(.name)"' 2>/dev/null)
  if [ -n "$a" ]; then gh api -H "Accept: application/octet-stream" repos/lovesbank/K9-Claude-Development/releases/assets/${a%%|*} > $H/k9restore/work/${a#*|}
  else git clone -q --depth 1 -b cloud-backup https://github.com/lovesbank/K9-Claude-Development $H/k9restore/work/old && cp "$(ls -t $H/k9restore/work/old/work/*.tar.gz | head -1)" $H/k9restore/work/; fi
  tar -xzf "$(ls -t $H/k9restore/work/*.tar.gz | head -1)" -C $H --skip-old-files K9_Cloud/LOG_ANALYSIS K9_Cloud/PARAMETER_OPTIMIZATION xcheck 2>/dev/null
fi
bash $B/k9.sh sync
echo "[5/5] 확인"
n=$(ls $B/DRIVING_LOGS/ORIGINAL | grep -c rlog); echo "  로그 $n구간"
cd $SRC && OP_ROOT=$SRC K9_TEST_RUNNER="python3 tools/k9lab/stub/run_tests.py" bash tools/k9/check.sh 2>&1 | tail -1
[ "$n" -gt 0 ] && timeout 600 bash $B/k9.sh table --budget 500 | tail -1
echo "끝. 실행: bash $B/k9.sh <명령>  (설명 $SRC/tools/k9lab/README.md)"
