#!/usr/bin/env bash
# A rerun can finish a draft left by a failed upload.
set -euo pipefail

tag=$GITHUB_REF_NAME
repo=$GITHUB_REPOSITORY
asset=output/pdf/PM100_Reference_Guide.pdf
expected="sha256:$(shasum -a 256 "$asset" | cut -d ' ' -f 1)"

# Resolve the current tag to its commit, including annotated tags.
tag_commit=$(gh api --method GET "repos/$repo/commits" \
    -f sha="refs/tags/$tag" -F per_page=1 --jq '.[0].sha')
if [[ "$tag_commit" != "$(git rev-parse HEAD)" ]]; then
    echo "The tag no longer points to the commit used to build the guide." >&2
    exit 1
fi

release() {
    gh release view "$tag" --repo "$repo" --json databaseId,isDraft,url
}

if ! metadata=$(release); then
    # --verify-tag also prevents accidentally recreating a deleted tag.
    gh release create "$tag" --repo "$repo" --draft --verify-tag \
        --title "PM100 Reference Guide v${tag#rel-}" \
        --notes "Download the printable PM100 engineer’s reference guide from the release assets."
    metadata=$(release)
fi

id=$(jq -er '.databaseId' <<<"$metadata")
draft=$(jq -r '.isDraft' <<<"$metadata")
asset_digest() {
    gh api --paginate "repos/$repo/releases/$id/assets" \
        --jq '.[] | select(.name == "PM100_Reference_Guide.pdf") | .digest'
}

digest=$(asset_digest)
if [[ "$digest" != "$expected" ]]; then
    if [[ "$draft" != true ]]; then
        echo "The published release has a missing or different PDF. Use a new tag for a revision." >&2
        exit 1
    fi
    gh release upload "$tag" "$asset" --repo "$repo" --clobber
    if [[ "$(asset_digest)" != "$expected" ]]; then
        echo "GitHub's uploaded asset digest differs from the local PDF." >&2
        exit 1
    fi
fi

if [[ "$draft" == true ]]; then
    gh release edit "$tag" --repo "$repo" --draft=false
fi
jq -r '.url' <<<"$metadata"
