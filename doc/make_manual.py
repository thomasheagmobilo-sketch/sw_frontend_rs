#!../.venv/bin/python

import os

# 1. get version
import subprocess
import re
import os
import sys

log_file = open("make_manual.log", "w")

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

print("get version...")
with open("typst/version.typ", "w") as f:
    f.write(f'#let version = "Version v{first}.{second}.{third}.{build}"\n')

# 2. extract menus
print("create menus...")
subprocess.run(
    ["cargo", "run"], 
    cwd="../core/tools",
    text=True,
    check=True,
    stdout=log_file,
    stderr=subprocess.STDOUT,
)

# 3. make manuals
print("make manual-de...")
subprocess.run(
    ["typst", "compile", "manual-de.typ"], 
    cwd="typst", 
    text=True,
    check=True,
    stdout=log_file,
    stderr=subprocess.STDOUT,
)

print("make manual-en...")
subprocess.run(
    ["typst", "compile", "manual-en.typ"], 
    cwd="typst", 
    text=True,
    check=True,
    stdout=log_file,
    stderr=subprocess.STDOUT,
)

# 4. copy manuals and rename them
os.popen(f"rm -f *.pdf")

version_str = f"v{first}-{second}-{third}-{build}"
print("copying manual-de...")

os.popen(f"cp typst/manual-de.pdf manual_de_{version_str}.pdf")

print("copying manual-en...")
os.popen(f"cp typst/manual-en.pdf manual_en_{version_str}.pdf")

# finished
log_file.close()
