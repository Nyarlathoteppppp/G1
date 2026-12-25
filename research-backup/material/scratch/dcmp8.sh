O=/tmp/claude-0/s/952302915169/scratchpad
one() { V=""; for r in 1 2.5 4 20; do V="$V --variants x_mode=5,degeneracy_ratio=0.5,x_dispute_ratio=$r"; done; $O/dev.sh $O/dm_$1_$3.txt realtime.benchmarks.degeneracy $1 --seeds 3 --seconds 40 --only "$2" $V; }
export -f one; export O
printf '%s\n' "follow|noise-aware + legs|L" "crowd|noise-aware + legs|L" "doors|noise-aware + legs|L" | xargs -P 4 -I{} bash -c 'IFS="|" read a b c <<< "{}"; one "$a" "$b" "$c"'
