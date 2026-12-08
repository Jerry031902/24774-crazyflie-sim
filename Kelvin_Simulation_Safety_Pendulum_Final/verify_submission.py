"""Verify copied content without launching a simulation or flight."""
from pathlib import Path
import csv,hashlib
root=Path(__file__).resolve().parent
rows=list(csv.DictReader((root/'SOURCE_MANIFEST_SHA256.csv').open()))
for r in rows:
 p=root/r['path']
 assert p.is_file(), 'Missing: '+r['path']
 assert hashlib.sha256(p.read_bytes()).hexdigest()==r['sha256'], 'Changed: '+r['path']
print('Verified',len(rows),'source/fixture files')
