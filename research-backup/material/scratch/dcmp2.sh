O=/tmp/claude-0/s/952302915169/scratchpad; cd /home/user/work/lio_dev
P="profile_step=0.075,profile_rise=3,profile_spread=1"
one() { $O/dev.sh $O/dd_$1_$3.txt realtime.benchmarks.degeneracy $1 --seeds 2 --seconds 40 --only "$2" --variants "profile_step=0" --variants "$P" --variants "$P,profile_spread=2"; }
export -f one; export O P
printf '%s\n' "follow|noise-aware + legs|L" "crowd|noise-aware + legs|L" "follow|noise-aware|N" "crowd|noise-aware|N" "doors|noise-aware + legs|L" "hall|noise-aware + legs|L" "niche|noise-aware + legs|L" "blank|noise-aware + legs|L" | xargs -P 3 -I{} bash -c 'IFS="|" read a b c <<< "{}"; one "$a" "$b" "$c"'
