P=/home/user/venvs/g1_adapter/bin/python
$P -I -m realtime.g1_adapter --mock --domain 91 --prefix rvl_ --duration 3 >/dev/null 2>&1 & sleep 1.5
$P -I -m realtime.g1_adapter --mock --domain 91 --prefix rvl_ --duration 1 2>&1 | tail -1; ls /dev/shm | grep rvl_; wait
$P -I -m realtime.g1_adapter --mock --rpc-timeout 5 2>&1 | tail -1; ls /dev/shm; rm -f /dev/shm/rvl_adapter.lock
$P -I -m realtime.g1_adapter.mock_robot --domain 92 --seconds 12 >/dev/null 2>&1 & sleep 1
$P -I -m realtime.g1_adapter.probe --mock --domain 92 --seconds 5 | sed -n 8,45p | cut -c1-220; wait
