O=/tmp/claude-0/s/952302915169/scratchpad
one() { V=""; for k in 1 0.3 0.1 0.03 0.01; do V="$V --variants x_mode=5,degeneracy_ratio=2.5,degeneracy_kept=$k"; done; $O/dev.sh $O/dk_$1_$3.txt realtime.benchmarks.degeneracy $1 --seeds 2 --seconds 40 --only "$2" $V; }
export -f one; export O
printf '%s\n' "doors|noise-aware|N" "blank|noise-aware|N" "hall|noise-aware|N" "niche|noise-aware|N" "doors|noise-aware + legs|L" "blank|noise-aware + legs|L" "follow|noise-aware + legs|L" "niche|noise-aware + legs|L" | xargs -P 4 -I{} bash -c 'IFS="|" read a b c <<< "{}"; one "$a" "$b" "$c"'
