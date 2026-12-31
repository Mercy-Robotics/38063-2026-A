"""Puts each fault back alone and shows whether its test fails, and why."""
import glob, os, re, shutil, subprocess, sys
import xml.etree.ElementTree as ET

RESULTS = 'TeamCode/build/test-results/testDebugUnitTest'
part, parts = int(sys.argv[1]), int(sys.argv[2])
bad = 0
for patch in sorted(glob.glob('faults/*.patch'))[part::parts]:
    name = os.path.basename(patch)[:-6]
    test = re.split('[#]', open(patch, encoding='utf-8').readline().split('TEST:')[1].strip())
    cls, method = test if len(test) == 2 else test[0].rsplit('.', 1)
    subprocess.run(['git', 'apply', patch], check=True)
    shutil.rmtree(RESULTS, ignore_errors=True)
    run = subprocess.run(['./gradlew', '--console=plain', ':TeamCode:testDebugUnitTest', '--tests', cls + '.' + method],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    cases = [c for f in glob.glob(RESULTS + '/*.xml') for c in ET.parse(f).getroot().iter('testcase')]
    why = [f.get('message') or f.get('type') for c in cases for f in list(c.findall('failure')) + list(c.findall('error'))]
    if not cases:
        verdict = 'DID NOT RUN'
        why = [l for l in run.stdout.splitlines() if 'error:' in l or 'What went wrong' in l][:3]
    else:
        verdict = 'CAUGHT' if why else 'NOT CAUGHT'
    bad += verdict != 'CAUGHT'
    print('FAULT', name, verdict, method, '|', ' '.join(' '.join(why).split())[:600], flush=True)
    subprocess.run(['git', 'apply', '-R', patch], check=True)
sys.exit(bad > 0)
