import sys
from pypdf import PdfReader
r=PdfReader(sys.argv[1]); open(sys.argv[2],'w').write('\n'.join((p.extract_text() or '') for p in r.pages)); print('pages',len(r.pages))
