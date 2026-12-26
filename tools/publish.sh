#!/bin/bash
# Puts dist/ on the gh-pages branch and on the Hugging Face Space. Run `npm run site` first.
set -euo pipefail
cd "$(dirname "$0")/.."
[ -f dist/play/index.html ] || { echo "Run: npm run site"; exit 1; }
export GIT_INDEX_FILE="$PWD/.git/pages-index"; rm -f "$GIT_INDEX_FILE"
git --work-tree=dist add -f -A .
T=$(git write-tree); P=$(git rev-parse -q --verify refs/heads/gh-pages || true)
C=$(git commit-tree "$T" ${P:+-p "$P"} -m "Site from $(git rev-parse --short main)")
unset GIT_INDEX_FILE; git update-ref refs/heads/gh-pages "$C"; git push -q origin gh-pages && echo "GitHub Pages: pushed"
cp page_hf/README.md dist/play/README.md; hf upload kaveh-kamali/PlayAnyWorld dist/play . --repo-type space --delete "assets/*" --commit-message "Site from $(git rev-parse --short main)" --quiet; rm dist/play/README.md; echo "Hugging Face: pushed"
