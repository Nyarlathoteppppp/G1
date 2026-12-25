cd /home/user/work/calibration
for e in basin "stream --length 60" repeat "fusion --start 80 --length 30"; do ./exp.sh ${e%% *} hdr_front $( [[ "$e" == *" "* ]] && echo ${e#* } ); done
