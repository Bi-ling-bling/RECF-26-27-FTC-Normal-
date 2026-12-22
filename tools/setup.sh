#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
fetch() {
    local url=$1 sha=$2
    shift 2
    curl -fsSL --retry 2 "$url" -o "$tmp/template.zip"
    echo "$sha  $tmp/template.zip" | sha256sum -c -
    unzip -nq "$tmp/template.zip" "$@"
}
fetch https://github.com/purduesigbots/pros/releases/download/4.2.3/kernel%404.2.3.zip \
    96e3615674598a2a7de2034b43cc0ecb12c6d0f5a005e2974993c271122470fa \
    'firmware/*' 'include/pros/*' include/api.h common.mk
fetch https://github.com/LemLib/LemLib/releases/download/v0.5.6/LemLib%400.5.6.zip \
    396923f36e8bd0ba2b29dda786c3987026c1927ecfbaf036f3b01ef3faa1f472 \
    firmware/LemLib.a 'include/lemlib/*' 'include/fmt/*'
