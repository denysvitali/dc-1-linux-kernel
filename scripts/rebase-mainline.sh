#!/bin/sh
# Rebase the clean linear DC-1 (jagar) patch series onto a newer mainline tag.
#
# Usage:
#   sh scripts/rebase-mainline.sh CURRENT_BASE_TAG NEW_MAINLINE_TAG [REMOTE]
#
# Example:
#   sh scripts/rebase-mainline.sh v7.4-rc6 v7.4 upstream-linux
set -eu

if [ "$#" -lt 2 ] || [ "$#" -gt 3 ]; then
	echo "usage: $0 CURRENT_BASE_TAG NEW_MAINLINE_TAG [REMOTE]" >&2
	exit 2
fi

old_base=$1
new_base=$2
remote=${3:-upstream-linux}

if [ -n "$(git status --porcelain)" ]; then
	echo "refusing to rebase with a dirty working tree" >&2
	exit 1
fi

if ! git rev-parse --verify "${new_base}^{commit}" >/dev/null 2>&1; then
	echo "fetching tag $new_base from $remote..."
	git fetch "$remote" tag "$new_base" --no-tags
fi

echo "rebasing $(git rev-parse --abbrev-ref HEAD) from $old_base onto $new_base..."
git rebase --onto "${new_base}^{commit}" "${old_base}^{commit}"

echo "rebased commits on top of $new_base:"
git log --oneline "${new_base}^{commit}..HEAD"
