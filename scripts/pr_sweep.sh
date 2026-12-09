#!/bin/bash
# One-line state per open PR: head, draft, mergeable, full-ci state, last coordinator comment vs head
R=HarmenGrosseDeters/geometry3Sharp
for p in $(gh api "repos/$R/pulls?state=open&per_page=100" --jq '.[].number'); do
  J=$(gh api repos/$R/pulls/$p)
  S=$(echo "$J" | jq -r .head.sha); D=$(echo "$J" | jq -r .draft); M=$(echo "$J" | jq -r .mergeable_state)
  L=$(echo "$J" | jq -r '[.labels[].name]|join(",")'); T=$(echo "$J" | jq -r '.title[0:55]')
  PT=$(gh api repos/$R/commits/$S --jq .commit.committer.date)
  CI=$(gh api repos/$R/commits/$S/status --jq '[.statuses[]|select(.context=="full-ci")|.state]|first // "none"')
  RV=$(gh api "repos/$R/issues/$p/comments?per_page=100" --jq '[.[]|select(.body|test("^Coordinator"))|.created_at]|last // "never"')
  FLAG=""
  [ "$M" = "dirty" ] && FLAG="$FLAG CONFLICT"
  [[ "$RV" < "$PT" ]] && FLAG="$FLAG UNREVIEWED-HEAD"
  echo "#$p ${S:0:8} draft=$D $M ci=$CI labels=$L pushed=$PT review=$RV |$FLAG| $T"
done
