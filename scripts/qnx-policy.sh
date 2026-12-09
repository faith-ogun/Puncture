#!/bin/sh
# Build the security policy for the secure image from what QNX recorded.
#
#   scripts/qnx-policy.sh
#
# Run it on the develop-mode image (scripts/qnx-image.sh develop) after exercising
# Puncture: boot, push, start and stop, both planners, runs, traces and the fault tests.
#
# 1. Copies the policy that QNX's secpolgenerate has generated (/dev/secpolgenerate/policy)
#    into <target>/local/secpol/generated.policy. On a secure image there is no generator,
#    so the last copy is used.
# 2. Stops if the generated rules let the planner's type connect to rm_needle: that would
#    mean something running as the planner reached for /dev/needle.
# 3. Takes out the generated rules for Puncture's four types and puts in the reviewed ones
#    from qnx/secpol/puncture.policy, giving <target>/local/secpol/puncture-system.policy.
#    Abilities that puncture.policy adds for a system type (such as the SSH login's
#    user_root_t) are written into that type's generated "allow ... self:ability" block:
#    the compiler silently drops a second such block for a type that already has one.
# 4. Compiles it (secpolcompile, in the qnx-build container) to
#    <target>/local/secpol/puncture-system.bin, which scripts/qnx-image.sh secure puts in the image.
#
# The policy files stay on this Mac with the image (only Puncture's own rules are committed).
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
target=${QNX_TARGET_DIR:-$HOME/qnxprojects/targets/puncture-qemu-aarch64le}
inside="/home/$(id -un)${target#"$HOME"}"
dir="$target/local/secpol"
mkdir -p "$dir"

if "$target/ssh.sh" "test -e /dev/secpolgenerate/policy" < /dev/null; then
    "$target/ssh.sh" "cat /dev/secpolgenerate/policy" < /dev/null > "$dir/generated.policy"
    cp "$dir/generated.policy" "$dir/generated-$(date +%Y%m%d-%H%M%S).policy"
    echo "generated policy, from the guest: $(wc -l < "$dir/generated.policy" | tr -d ' ') lines"
else
    [ -f "$dir/generated.policy" ] || { echo "no secpolgenerate on the guest and no saved copy: boot the develop image" >&2; exit 1; }
    echo "the guest has no secpolgenerate (secure image); using the saved $dir/generated.policy"
fi

python3 - "$dir/generated.policy" "$here/qnx/secpol/puncture.policy" "$dir/puncture-system.policy" <<'PY'
import re, sys
gen, ours, out = sys.argv[1:]
text = open(gen).read()
blocks = re.split(r'(?m)^(?=# === )', text)
kept, puncture = [], {}
for b in blocks:
    m = re.match(r'# === Rules for type (puncture_\w+) ', b)
    if m:
        puncture[m.group(1)] = b
    else:
        kept.append(b)
planner = puncture.get('puncture_planner_t', '')
if 'puncture_needle_t' in planner:
    sys.exit('the generated rules let puncture_planner_t connect to puncture_needle_t: find out why before going on')
for t in ('puncture_force_t', 'puncture_needle_t', 'puncture_guard_t', 'puncture_planner_t'):
    if not re.search(r'(?m)^type %s;' % t, text):
        sys.exit('the generated policy does not declare %s: run Puncture on the develop image first' % t)
system = ''.join(kept)
ours_text = open(ours).read()
# Abilities for system types go into that type's generated block.
def merge(m):
    global system
    t, body = m.group(1), m.group(2)
    if t.startswith('puncture_'):
        return m.group(0)
    head = 'allow %s self:ability {' % t
    if head not in system:
        sys.exit('puncture.policy adds abilities for %s, which the generated policy has no block for' % t)
    system = system.replace(head, head + '\n' + body.rstrip('\n'), 1)
    print('merged into the generated block for %s:%s' % (t, ' '.join(body.split())))
    return '# (merged into the generated rules for %s by scripts/qnx-policy.sh)\n' % t
ours_text = re.sub(r'(?m)^allow (\w+) self:ability \{\n(.*?)^\};\n', merge, ours_text, flags=re.S)
# Write a new file and rename it into place: the qnx-build container's view of the Mac's
# folders can keep serving the old contents of a file that is overwritten in place.
import os
with open(out + '.new', 'w') as f:
    f.write(system.rstrip() + '\n\n# === Puncture (qnx/secpol/puncture.policy, reviewed) ============\n')
    f.write(ours_text)
os.replace(out + '.new', out)
print('replaced the generated rules for %d Puncture types with the reviewed ones' % len(puncture))
PY

mac=$(cksum < "$dir/puncture-system.policy")
for _ in 1 2 3 4 5; do   # listing the folder refreshes the container's view
    seen=$(docker exec qnx-build sh -c 'ls "${1%/*}" >/dev/null; cksum < "$1"' check \
        "$inside/local/secpol/puncture-system.policy" 2>/dev/null || true)
    [ "$mac" = "$seen" ] && break
    sleep 1
done
[ "$mac" = "$seen" ] || { echo "the container sees an old copy of puncture-system.policy" >&2; exit 1; }
docker exec qnx-build bash -lc '
  source "$HOME/qnx800/qnxsdp-env.sh" >/dev/null
  rm -f "$1.bin" && secpolcompile -o "$1.bin" "$1.policy"
' policy-wrapper "$inside/local/secpol/puncture-system"
echo "compiled: $dir/puncture-system.bin (cksum $(cksum < "$dir/puncture-system.bin" | cut -d' ' -f1))"
