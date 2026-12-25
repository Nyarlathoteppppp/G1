O=/tmp/claude-0/s/952302915169/scratchpad
one() { V=""; for r in 0.5 0.7 1.0; do V="$V --variants x_mode=5,degeneracy_ratio=$r"; done; $O/dev.sh $O/dl_$1_$3.txt realtime.benchmarks.degeneracy $1 --seeds 2 --seconds 40 --only "$2" $V; }
export -f one; export O
printf '%s\n' "niche|noise-aware + legs|L" "doors|noise-aware + legs|L" "blank|noise-aware + legs|L" "hall|noise-aware + legs|L" "follow|noise-aware + legs|L" "crowd|noise-aware + legs|L" "niche|noise-aware|N" "hall|noise-aware|N" "blank|noise-aware|N" "doors|noise-aware|N" | xargs -P 4 -I{} bash -c 'IFS="|" read a b c <<< "{}"; one "$a" "$b" "$c"'
