#!../../.venv/bin/python

import subprocess
import re
import os
import sys

git_branch = subprocess.check_output("git rev-parse --abbrev-ref HEAD", shell=True).decode('utf-8')[:-1]
if not (len(sys.argv) > 1 and sys.argv[1]=='-i'): 
    if git_branch != 'master': 
        print(f"Branch is '{git_branch}' - not master, change branch first or use -i option!")
        sys.exit(1)

version_string = subprocess.check_output("git describe --always --dirty --tags", shell=True).decode('utf-8')
if not (len(sys.argv) > 1 and sys.argv[1]=='-i'): 
    if "dirty" in version_string:
        print("Project is not in a consistent state, please comit first or use -i option!")
        sys.exit(1)

first = 0xff
second = 0xff
third = 0xff
build = 0xff

# Formate von 'git describe':
#   vA.B.C-N-gHASH  Tag mit drei Stellen plus N Commits: build = N
#   vA.B.C          Tag mit drei Stellen: build = 0
#   vA.B.C.D        Tag mit vier Stellen: build = D
#   vA.B.C.D-N-gH   Tag mit vier Stellen plus N Commits: nur mit -i (Entwicklungsstand), build = D + N
match = re.match(r'v(?P<first>[0-9]+)\.(?P<second>[0-9]+)\.(?P<third>[0-9]+)(?:\.(?P<fourth>[0-9]+))?(?:-(?P<count>[0-9]+)-g[0-9a-f]+)?', version_string)
if match is None:
    print("Something went wrong getting the TAG version information!: ", version_string)
    sys.exit(1)
first = int(match.group('first'))
second = int(match.group('second'))
third = int(match.group('third'))
if match.group('fourth') is None:
    build = int(match.group('count') or 0)
elif match.group('count') is None:
    build = int(match.group('fourth'))
elif len(sys.argv) > 1 and sys.argv[1] == '-i':
    build = int(match.group('fourth')) + int(match.group('count'))
else:
    print(f"Tag v{first}.{second}.{third}.{match.group('fourth')} plus {match.group('count')} Commits ergibt keine eindeutige Version, neuen Tag setzen oder -i verwenden!")
    sys.exit(1)
if build > 255:
    print(f"Build-Nummer {build} passt nicht in ein Byte (höchstens 255)!")
    sys.exit(1)

git_hash = subprocess.check_output("git log -1 --format=%h", shell=True).decode('utf-8')[:-2]
git_time = subprocess.check_output("git show --no-patch --pretty=%cI", shell=True).decode('utf-8')[:-2]
git_tag = subprocess.check_output("git describe --tags", shell=True).decode('utf-8')[:-1]

print('sw_version: ', f'{first}-{second}-{third}-{build}')
print('git_hash:   ', git_hash)
print('git_time:   ', git_time)
print('git_tag:    ', git_tag)


print('create:      pack.toml')
with open("scripts/template_pack.toml", "r") as file:
    content = file.read()

content = content \
    .replace('@sw_version@', f'{first}.{second}.{third}.{build}') \
    .replace('@sw_version_fn@', f'{first}-{second}-{third}-{build}')

with open("pack.toml", "w") as file:
    file.write(content)


VERSION_FILE = 'src/utils/version.rs'
print("create      ", VERSION_FILE)
with open("scripts/template_version.rs", "r") as file:
    content = file.read()

content = content \
    .replace('[0xff, 0xff, 0xff, 0xff]', f'[{first}, {second}, {third}, {build}]') \
    .replace('@git_hash@', git_hash) \
    .replace('@git_time@', git_time) \
    .replace('@git_tag@', git_tag)

with open(VERSION_FILE, "w") as file:
    file.write(content)


print("Manipulate:  Cargo.toml")
with open("Cargo.toml", 'r') as file:
    content = file.read()

with open("Cargo.toml", "w") as file:
    for line in content.splitlines():
        if line[:10] == "version = ":
            line = f'version = "{first}.{second}.{third}"'
        file.write(line + '\n')