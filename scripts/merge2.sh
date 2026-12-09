#!/bin/bash
R=HarmenGrosseDeters/geometry3Sharp
cd /home/user/geometry3Sharp
declare -A H=( [2368]=c3f824e78fcbd9f67bd07e86f34ac4e4778f60d2 [2369]=0e9f6c111aad62f66c6ac61cb10041b56b7d14ac [2370]=13b2d4fa20011e995045a46605d69b4c9b4a9573 [2377]=486a7ffb03bc4561d71053d19677548f7a4f04b8 )
declare -A DONE
START=$(date +%s)
while true; do
  left=0
  for n in "${!H[@]}"; do
    [ -n "${DONE[$n]}" ] && continue
    j=$(gh api repos/$R/pulls/$n 2>/dev/null) || { left=1; continue; }
    merged=$(jq -r .merged <<<"$j"); head=$(jq -r .head.sha <<<"$j"); st=$(jq -r .state <<<"$j")
    if [ "$merged" = true ]; then echo "$(date -u +%H:%M) #$n merged (elsewhere or done)"; DONE[$n]=1; continue; fi
    if [ "$st" != open ]; then echo "$(date -u +%H:%M) #$n closed"; DONE[$n]=1; continue; fi
    if [ "$head" != "${H[$n]}" ]; then echo "$(date -u +%H:%M) #$n HEAD CHANGED to $head - not merging"; exit 3; fi
    ms=$(jq -r .mergeable_state <<<"$j")
    if [ "$ms" = dirty ]; then echo "$(date -u +%H:%M) #$n CONFLICT (mergeable_state dirty, no CI will run)"; exit 3; fi
    fc=$(gh api repos/$R/commits/$head/status --jq '[.statuses[]|select(.context=="full-ci")][0].state' 2>/dev/null)
    if [ "$fc" = success ]; then
      git fetch -q origin master $head 2>/dev/null
      if [ "$(git merge-tree --write-tree origin/master $head 2>/dev/null | wc -l)" = 1 ]; then
        if gh api -X PUT repos/$R/pulls/$n/merge -f merge_method=merge -f sha=$head >/dev/null 2>&1; then echo "$(date -u +%H:%M) #$n MERGED"; DONE[$n]=1; continue
        else echo "$(date -u +%H:%M) #$n merge call failed"; fi
      else echo "$(date -u +%H:%M) #$n CONFLICT with master"; exit 3; fi
    elif [ "$fc" = failure ] || [ "$fc" = error ]; then echo "$(date -u +%H:%M) #$n full-ci $fc"; exit 3
    elif [ -z "$fc" ] || [ "$fc" = null ]; then
      runs=$(gh api "repos/$R/actions/runs?head_sha=$head&per_page=20" --jq '[.workflow_runs[]|select(.name=="CI" and .status!="completed")]|length' 2>/dev/null)
      if [ $(( $(date +%s) - START )) -gt 600 ] && [ "${runs:-0}" = 0 ]; then echo "$(date -u +%H:%M) #$n NO CI running after 10 min"; exit 3; fi
    fi
    left=1
  done
  [ $left = 0 ] && { echo "all done"; exit 0; }
  sleep 300
done
