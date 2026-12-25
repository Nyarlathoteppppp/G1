O=/tmp/claude-0/s/952302915169/scratchpad
one() { $O/snap.sh s4 $O/dn_$1_$3.txt realtime.benchmarks.degeneracy $1 --seeds 3 --seconds 40 --only "$2" --variants profile_step=0.075 --variants profile_step=0; }
export -f one; export O
printf '%s\n' "follow|noise-aware + legs|L" "niche|noise-aware + legs|L" "doors|noise-aware + legs|L" "blank|noise-aware + legs|L" "hall|noise-aware + legs|L" "niche|noise-aware|N" "doors|noise-aware|N" "blank|noise-aware|N" "hall|noise-aware|N" | xargs -P 2 -I{} bash -c 'IFS="|" read a b c <<< "{}"; one "$a" "$b" "$c"'
