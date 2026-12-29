#!/usr/bin/env bash
# Publishes the robot images that passed CI's smoke test: the publish job in
# .github/workflows/robot_container.yml runs it on noetic-devel. It doesn't run the images. It reads
# the archives that the two build jobs saved, checks their platform and commit, copies them to the
# registry, and combines them under one name for both architectures:
#   <image>:noetic-<commit>-amd64, -arm64   the image of each architecture
#   <image>:noetic-<commit>-index           the combined index before it is checked
#   <image>:noetic-<commit>                 both: published once per commit, a rerun reuses it
#   <image>:noetic                          the newest: it moves only forward in git history
# Usage, in a git checkout with the whole history, with skopeo, jq and docker buildx:
#   publish_image.sh <image> <commit> <archive folder>
# The archive folder holds robot-image-amd64/robot-image.tar.gz and robot-image-arm64/robot-image.tar.gz.
# FIRST_PUBLICATION=true allows the first publication of a package that the registry won't let
# this job read before it exists (step 2). INSECURE_REGISTRY=true is for a local test registry.
#
# Steps:
#   1. Check both archives: each holds the image for its architecture, built from this commit.
#      Their description label, which the Dockerfile sets, becomes the index's description.
#   2. Ask the registry whether the version and noetic exist. Only a first publication may
#      create the package first, under the tag first-publication.
#   3. Publish the version, unless it exists: copy both images, combine them under the tag
#      <version>-index, check that this index holds exactly the two copies, and then give its
#      digest the version's tag.
#   4. Reuse the version if it exists: check its index, without a write.
#   5. Move noetic to the version if noetic is missing or at an earlier commit.
#   6. Write what was published to the job summary.
set -euo pipefail
# Keep errexit in command substitutions that read the registry.
shopt -s inherit_errexit

readonly REVISION=org.opencontainers.image.revision
readonly DESCRIPTION_KEY=org.opencontainers.image.description
readonly INDEX_TYPE=application/vnd.oci.image.index.v1+json
readonly ARCHITECTURES=(amd64 arm64)
# What the registry says about a tag (read_tag_state)
readonly PRESENT=present MISSING=missing UNREADABLE=unreadable
# What happens to noetic, by its commit and this version's commit (decide_noetic_update)
readonly MOVE=move STAY=stay SAME=same
# A read that gives neither present nor missing is tried this often, with this pause between
readonly READ_TRIES=3
readonly READ_PAUSE=15 # s

# Set by main from the arguments: the image, the commit, the archive folder and the version
image='' commit='' archives='' version=''
# A temporary folder for the digests of the copies, removed at the exit
work=''
# The options of skopeo's writes and reads (set_registry_options)
copy_options=()
read_options=()
# The images' description, from the amd64 archive's label (step 1)
description=''
# What the registry said about the version and noetic (step 2)
version_state='' noetic_state=''
# The digest of each architecture's copy, by architecture (step 3)
declare -A copied_digests=()
# The checked index of the version: its digest and its images (steps 3 and 4)
index_digest='' index_images=''

print_usage() {
  echo "Usage: $0 <image> <commit> <archive folder>"
}

# skopeo copies each archive with OCI manifests: only then can the combined index carry
# annotations. Docker's own push from its classic image store would send Docker's format.
# skopeo also asks the registry whether a tag exists (read_tag_state), with the same login as the
# copies.
set_registry_options() {
  local auth_file=${DOCKER_CONFIG:-$HOME/.docker}/config.json
  copy_options=(--format oci)
  read_options=()
  if [ "${INSECURE_REGISTRY:-}" = true ]; then
    copy_options+=(--dest-tls-verify=false)
    read_options+=(--tls-verify=false)
  fi
  if [ -f "$auth_file" ]; then
    copy_options+=(--dest-authfile "$auth_file")
    read_options+=(--authfile "$auth_file")
  fi
}

fail() {
  echo "$*" >&2
  exit 1
}

print_archive_path() {
  echo "$archives/robot-image-$1/robot-image.tar.gz"
}

# The sha256 digest of a tag or digest reference. A missing or malformed digest stops the job, so
# that two missing digests never compare as equal.
read_digest() {
  local digest
  if ! digest=$(docker buildx imagetools inspect "$1" --format '{{json .Manifest}}' |
    jq -er '.digest | strings | select(test("^sha256:[0-9a-f]{64}\\z"))'); then
    fail "The registry gives no sha256 digest for $1"
  fi
  echo "$digest"
}

read_index_raw() {
  docker buildx imagetools inspect "$1" --raw
}

# Check the original platform fields before writing "<digest> <os>/<architecture>" lines.
# Bash's read would strip a trailing space from an architecture.
list_index_images() {
  jq -er '
    def check_index_platforms:
      if (map([.platform.os, .platform.architecture]) | sort) == [["linux", "amd64"], ["linux", "arm64"]]
      then .
      else error("expected one image for linux/amd64 and one for linux/arm64, got \(map(.platform))")
      end;
    [.manifests[] | select(.annotations["vnd.docker.reference.type"] != "attestation-manifest")]
    | check_index_platforms
    | .[]
    | if (.digest | type == "string" and test("^sha256:[0-9a-f]{64}\\z"))
      then "\(.digest) \(.platform.os)/\(.platform.architecture)"
      else error("invalid image digest for \(.platform): \(.digest)") end' <<<"$1"
}

# Step 1. The checks of an archive's image config. Each value is compared inside jq, so that a
# label with a line feed at its end never matches: Bash's $( ) would remove that line feed.

read_archive_config() {
  skopeo inspect --config "docker-archive:$(print_archive_path "$1")"
}

# The description label of the amd64 archive, which both archives must carry
read_images_description() {
  read_archive_config amd64 |
    jq -er --arg key "$DESCRIPTION_KEY" '.config.Labels[$key] | strings | select(length > 0)' ||
    fail "robot-image-amd64 has no description label"
}

check_archive_platform() {
  local architecture=$1 config=$2
  jq -e --arg platform "linux/$architecture" '"\(.os)/\(.architecture)" == $platform' \
    <<<"$config" > /dev/null ||
    fail "robot-image-$architecture holds an image for $(jq -c '[.os, .architecture]' <<<"$config"), not linux/$architecture"
}

check_archive_revision() {
  local architecture=$1 config=$2
  jq -e --arg label "$REVISION" --arg commit "$commit" '.config.Labels[$label] == $commit' \
    <<<"$config" > /dev/null ||
    fail "robot-image-$architecture has the revision $(jq -c --arg label "$REVISION" '.config.Labels[$label]' <<<"$config"), not $commit"
}

check_archive_description() {
  local architecture=$1 config=$2
  jq -e --arg key "$DESCRIPTION_KEY" --arg description "$description" \
    '.config.Labels[$key] == $description' <<<"$config" > /dev/null ||
    fail "robot-image-$architecture has another description than robot-image-amd64"
}

# Step 1, the runner of the archive's checks
check_archive() {
  local architecture=$1 config
  config=$(read_archive_config "$architecture")
  check_archive_platform "$architecture" "$config"
  check_archive_revision "$architecture" "$config"
  check_archive_description "$architecture" "$config"
}

# Step 2. A refusal of the registry: why the registry refused the read of a tag, or status 1 for
# an error that is no refusal. Each refusal is recognized by the text that skopeo prints for it:
#   denied, unauthorized   The registry denies the request for this tag's manifest.
#   name unknown           The registry doesn't know the repository.
#   token 403              The registry's token service refuses a token.
# Each means that this job can't see the package, which only the first publication may answer
# with a write (read_tag_states).
print_refusal_reason() {
  local error=$1 manifest_request=$2
  if grep -q -F "$manifest_request: denied" <<<"$error"; then
    echo "the registry denies the read"
  elif grep -q -F "$manifest_request: unauthorized" <<<"$error"; then
    echo "the registry wants another login"
  elif grep -q -F "$manifest_request: name unknown" <<<"$error"; then
    echo "the registry doesn't know the repository"
  elif grep -q -F "Requesting bearer token: invalid status code from registry 403 (Forbidden)" \
    <<<"$error"; then
    echo "the token service refuses a token (403)"
  else
    return 1
  fi
}

# Step 2. What the registry says about a tag, <image>:<tag>: PRESENT, MISSING or UNREADABLE.
#   PRESENT      The registry returned the tag's manifest.
#   MISSING      The registry answered the request for this tag's manifest with its error code
#                MANIFEST_UNKNOWN, which skopeo prints as "manifest unknown". Only this answer
#                counts. Other failures can read alike: a login helper that isn't installed and a
#                token service that answers 404 both print "not found", and neither says anything
#                about the tag.
#   UNREADABLE   The registry refuses (print_refusal_reason). The refusal and the tag go to
#                stderr, so that the job's log says which one it was.
# The texts that skopeo prints carry this tag and repository. A text that skopeo words
# differently one day is none of them, and the job stops. A read that gives neither PRESENT nor
# MISSING is tried READ_TRIES times. After that, an error that is no refusal stops the job: a
# failed login, a file that can't be read, an error of the token service or of the connection.
read_tag_state() {
  local reference=$1 error='' try reason
  local repository=${reference%:*} tag=${reference##*:}
  local manifest_request="reading manifest $tag in $repository"
  for ((try = 1; try <= READ_TRIES; try++)); do
    if [ "$try" -gt 1 ]; then
      sleep "$READ_PAUSE"
    fi
    if error=$(skopeo inspect --raw "${read_options[@]}" "docker://$reference" 2>&1 > /dev/null); then
      echo "$PRESENT"
      return
    fi
    if grep -q -F "$manifest_request: manifest unknown" <<<"$error"; then
      echo "$MISSING"
      return
    fi
  done
  if reason=$(print_refusal_reason "$error" "$manifest_request"); then
    echo "$reference: $reason" >&2
    echo "$UNREADABLE"
    return
  fi
  echo "$error" >&2
  exit 1
}

# Step 2. Sets version_state and noetic_state
read_tag_states() {
  version_state=$(read_tag_state "$version")
  noetic_state=$(read_tag_state "$image:noetic")
}

# Step 2. A package that doesn't exist yet may be unreadable instead of missing. Only a run with
# FIRST_PUBLICATION=true, with both tags unreadable, may create the package.
first_publication_is_allowed() {
  [ "${FIRST_PUBLICATION:-}" = true ] && [ "$version_state" = "$UNREADABLE" ] &&
    [ "$noetic_state" = "$UNREADABLE" ]
}

# Step 2. The first publication: the amd64 image that step 1 checked, under the tag
# first-publication, which nothing else uses
create_first_package() {
  echo "First publication: the registry doesn't let this job read $image. Creating it."
  skopeo copy "${copy_options[@]}" "docker-archive:$(print_archive_path amd64)" \
    "docker://$image:first-publication"
}

check_tags_are_readable() {
  if [ "$version_state" = "$UNREADABLE" ] || [ "$noetic_state" = "$UNREADABLE" ]; then
    fail "The registry doesn't let this job read $version or $image:noetic"
  fi
}

# Steps 3 and 4. The checks of an index of the version: an OCI index for this commit, with the
# images' description and exactly one image per architecture, each built for its platform from
# this commit.

check_index_type() {
  jq -e --arg type "$INDEX_TYPE" '.mediaType == $type' <<<"$2" > /dev/null ||
    fail "$1: expected an OCI index, got $(jq -c '.mediaType' <<<"$2")"
}

check_index_revision() {
  jq -e --arg label "$REVISION" --arg commit "$commit" '.annotations[$label] == $commit' \
    <<<"$2" > /dev/null ||
    fail "$1: expected index revision $commit, got $(jq -c --arg label "$REVISION" '.annotations[$label]' <<<"$2")"
}

check_index_description() {
  jq -e --arg key "$DESCRIPTION_KEY" --arg description "$description" \
    '.annotations[$key] == $description' <<<"$2" > /dev/null ||
    fail "$1 lacks the images' description"
}

# Each image of the index, from the checked list of its images (list_index_images)
check_index_images() {
  local image_digest platform config
  while read -r image_digest platform; do
    config=$(docker buildx imagetools inspect "$image@$image_digest" --format '{{json .Image}}')
    jq -e --arg platform "$platform" --arg label "$REVISION" --arg commit "$commit" \
      '"\(.os)/\(.architecture)" == $platform and .config.Labels[$label] == $commit' \
      <<<"$config" > /dev/null ||
      fail "$1's $platform entry holds an image for $(jq -c --arg label "$REVISION" '[.os, .architecture, .config.Labels[$label]]' <<<"$config"), not $platform $commit"
  done <<<"$2"
}

# Steps 3 and 4. Check the listing's exit status before reading any rows. The copy check and
# the job summary use the same list as the child image checks.
read_and_check_index() {
  local reference=$1 index_raw
  index_raw=$(read_index_raw "$reference") || fail "Could not read the index for $reference"
  check_index_type "$reference" "$index_raw"
  check_index_revision "$reference" "$index_raw"
  check_index_description "$reference" "$index_raw"
  index_images=$(list_index_images "$index_raw") || fail "Could not list the images in $reference"
  check_index_images "$reference" "$index_images"
}

# Step 3. A new index must hold the two images that this run copied, each under its platform.
# The staging tag can be read back from another run's write: the digests tell the two apart.
check_index_holds_the_copies() {
  local copied_images index_images_sorted
  copied_images=$(printf '%s linux/amd64\n%s linux/arm64\n' "${copied_digests[amd64]}" \
    "${copied_digests[arm64]}" | LC_ALL=C sort)
  index_images_sorted=$(LC_ALL=C sort <<<"$2")
  if [ "$index_images_sorted" != "$copied_images" ]; then
    fail "$1 doesn't hold the two images that this run copied: $(paste -sd' ' <<<"$index_images_sorted")"
  fi
}

# Step 3. Copy one archive to the tag of its architecture, and keep the copy's digest
copy_archive() {
  local architecture=$1 digest
  skopeo copy "${copy_options[@]}" --digestfile "$work/$architecture" \
    "docker-archive:$(print_archive_path "$architecture")" "docker://$version-$architecture"
  digest=$(< "$work/$architecture")
  if ! [[ $digest =~ ^sha256:[0-9a-f]{64}$ ]]; then
    fail "skopeo reports no sha256 digest for the $architecture copy"
  fi
  copied_digests[$architecture]=$digest
}

# Give a digest of the image a tag, and check that the tag points to that digest
tag_digest() {
  local tag_reference=$1 digest=$2 reported_digest
  docker buildx imagetools create --tag "$tag_reference" "$image@$digest"
  reported_digest=$(read_digest "$tag_reference")
  if [ "$reported_digest" != "$digest" ]; then
    fail "$tag_reference doesn't point to $digest"
  fi
}

# Step 3. The version's tag goes only to an index that passed the checks and holds the two copies.
publish_version() {
  local architecture candidate_digest
  for architecture in "${ARCHITECTURES[@]}"; do
    copy_archive "$architecture"
  done
  docker buildx imagetools create --tag "$version-index" \
    --annotation "index:$DESCRIPTION_KEY=$description" \
    --annotation "index:$REVISION=$commit" \
    "$image@${copied_digests[amd64]}" "$image@${copied_digests[arm64]}"
  candidate_digest=$(read_digest "$version-index")
  read_and_check_index "$image@$candidate_digest"
  check_index_holds_the_copies "$image@$candidate_digest" "$index_images"
  tag_digest "$version" "$candidate_digest"
  index_digest=$candidate_digest
}

# Step 4. A version that exists is checked and reused, never written again
reuse_version() {
  echo "$version is published already: reusing it, unchanged"
  index_digest=$(read_digest "$version")
  read_and_check_index "$image@$index_digest"
}

# Step 5. noetic's commit, from its index's annotation: the full ID of a commit of this
# repository's history, not of a tag or any other object, and nothing after the 40 digits
read_noetic_commit() {
  local noetic_raw noetic_commit object_type
  noetic_raw=$(read_index_raw "$image:noetic") || fail "Could not read the index for $image:noetic"
  if ! noetic_commit=$(jq -er --arg label "$REVISION" \
    '.annotations[$label] | strings | select(test("^[0-9a-f]{40}\\z"))' <<<"$noetic_raw"); then
    fail "$image:noetic has the commit annotation $(jq -c --arg label "$REVISION" '.annotations[$label]' <<<"$noetic_raw"), which isn't a commit of this repository"
  fi
  object_type=$(git cat-file -t "$noetic_commit") ||
    fail "Could not read the object type of $noetic_commit for $image:noetic"
  if [ "$object_type" != commit ]; then
    fail "$image:noetic names a $object_type object ($noetic_commit) instead of a commit"
  fi
  echo "$noetic_commit"
}

# Step 5. Only status 1 means that the first commit isn't an ancestor of the second.
is_ancestor() {
  local status=0
  git merge-base --is-ancestor "$1" "$2" || status=$?
  case "$status" in
    0|1) return "$status" ;;
    *) fail "Could not check whether $1 is an ancestor of $2 (git exited with $status)" ;;
  esac
}

# Step 5. MOVE if noetic's commit is earlier than this one, STAY if it is later, SAME if it is this
# one. Commits that are neither before nor after each other stop the job.
decide_noetic_update() {
  local noetic_commit=$1
  if [ "$noetic_commit" = "$commit" ]; then
    echo "$SAME"
  elif is_ancestor "$noetic_commit" "$commit"; then
    echo "$MOVE"
  elif is_ancestor "$commit" "$noetic_commit"; then
    echo "$STAY"
  else
    fail "$image:noetic has the commit $noetic_commit, which isn't before or after $commit in git history"
  fi
}

move_noetic_to_the_version() {
  tag_digest "$image:noetic" "$index_digest"
  echo "$image:noetic is now $version"
}

# Step 5. noetic moves only forward: from the commit it has now to a later one
update_noetic() {
  local noetic_commit decision noetic_digest
  if [ "$noetic_state" = "$MISSING" ]; then
    move_noetic_to_the_version
    return
  fi
  noetic_commit=$(read_noetic_commit)
  decision=$(decide_noetic_update "$noetic_commit")
  case "$decision" in
    "$MOVE") move_noetic_to_the_version ;;
    "$STAY") echo "$image:noetic stays at the later commit $noetic_commit" ;;
    "$SAME")
      noetic_digest=$(read_digest "$image:noetic")
      if [ "$noetic_digest" != "$index_digest" ]; then
        fail "$image:noetic has the commit $commit, but not the digest $index_digest"
      fi
      echo "$image:noetic is $version already"
      ;;
    *) fail "No decision for $image:noetic: $decision" ;;
  esac
}

# Step 6. What was published, from the index that step 3 or 4 checked
write_summary() {
  local image_digest platform
  {
    echo "| Published | |"
    echo "|:--|:--|"
    echo "| Version | \`$version\` |"
    echo "| Index | \`$image@$index_digest\` |"
    while read -r image_digest platform; do
      echo "| $platform | \`$image_digest\` |"
    done <<<"$index_images"
    echo "| Commit | \`$commit\` |"
    if [ -n "${GITHUB_RUN_ID:-}" ]; then
      echo "| Run | $GITHUB_SERVER_URL/$GITHUB_REPOSITORY/actions/runs/$GITHUB_RUN_ID |"
    fi
  } | tee -a "${GITHUB_STEP_SUMMARY:-/dev/null}"
}

main() {
  if [ "$#" -ne 3 ]; then
    print_usage >&2
    exit 2
  fi
  image=$1 commit=$2 archives=$3
  version=$image:noetic-$commit
  work=$(mktemp -d)
  trap 'rm -rf "$work"' EXIT
  set_registry_options
  # Step 1, check both archives: before any write, also before a first publication
  description=$(read_images_description)
  check_archive amd64
  check_archive arm64
  # Step 2, read the tags, again after a first publication
  read_tag_states
  if first_publication_is_allowed; then
    create_first_package
    read_tag_states
  fi
  check_tags_are_readable
  # Steps 3 and 4, publish the version, or reuse it
  case "$version_state" in
    "$MISSING") publish_version ;;
    "$PRESENT") reuse_version ;;
    *) fail "No step for the answer '$version_state' about $version" ;;
  esac
  # Step 5, move noetic forward
  update_noetic
  # Step 6, the summary
  write_summary
}

main "$@"
