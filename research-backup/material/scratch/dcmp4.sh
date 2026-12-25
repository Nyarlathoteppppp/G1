O=/tmp/claude-0/s/952302915169/scratchpad
one() { $O/dev.sh $O/df_$1_$3.txt realtime.benchmarks.degeneracy $1 --seeds 2 --seconds 40 --only "$2" --variants "x_mode=0" --variants "x_mode=3" --variants "x_mode=3,x_tilt=0.1" --variants "x_mode=3,x_tilt=0.5"; }
export -f one; export O
printf '%s\n' "niche|noise-aware + legs|L" "doors|noise-aware + legs|L" "blank|noise-aware + legs|L" "hall|noise-aware + legs|L" "follow|noise-aware + legs|L" "niche|noise-aware|N" "hall|noise-aware|N" "blank|noise-aware|N" | xargs -P 4 -I{} bash -c 'IFS="|" read a b c <<< "{}"; one "$a" "$b" "$c"'
