cd /home/user/work/lingbot_review/snap; D=/home/user/work/lingbot_review
for s in 0 1 2; do
nice -n 10 /home/user/venvs/lingbot_local/bin/python -I -c "import sys; sys.path.insert(0,'.'); sys.argv=['x','sim','office','--max-time','60','--backend','none','--seed','$s']; from realtime.benchmarks import lingbot_local as b; import realtime; assert 'snap' in realtime.__path__[0] or print(realtime.__path__); b.main()" 2>&1 | tail -1 | sed "s/^/none $s /"
nice -n 10 /home/user/venvs/lingbot_local/bin/python -I -c "import sys; sys.path.insert(0,'.'); sys.argv=['x','sim','office','--max-time','60','--backend','openvino:bf16','--onnx','/home/user/work/lingbot_local/onnx','--threads','2','--latency','draw','--seed','$s']; from realtime.benchmarks import lingbot_local as b; b.main()" 2>&1 | tail -1 | sed "s/^/apply $s /"
done
echo done
