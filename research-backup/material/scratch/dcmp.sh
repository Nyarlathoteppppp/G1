O=/tmp/claude-0/s/952302915169/scratchpad; cd /home/user/work/lio_dev
P="profile_step=0.075,profile_rise=3,profile_spread=1"
one() { # scene method tag
  $O/dev.sh $O/dc_$1_$3.txt realtime.benchmarks.degeneracy $1 --seeds 2 --seconds 40 --only "$2" --variants "profile_step=0" --variants "$P" --variants "$P,degeneracy_sigma=1e9"
}
export -f one; export O P
printf '%s\n' "niche|noise-aware + legs|L" "doors|noise-aware + legs|L" "blank|noise-aware + legs|L" "hall|noise-aware + legs|L" "niche|noise-aware|N" "doors|noise-aware|N" "hall|noise-aware|N" | xargs -P 3 -I{} bash -c 'IFS="|" read a b c <<< "{}"; one "$a" "$b" "$c"'
