shopt -s globstar
git checkout HEAD -- intern/cycles
rm -f ref-refactor/tmp/*
#./ref-refactor/analyze.py --diff ref-refactor/diffs/ctx_api.diff source
#./ref-refactor/analyze.py --diff ref-refactor/diffs/operator_methods.diff source
#./ref-refactor/analyze.py --diff ref-refactor/diffs/ctx_api_v2.diff source
#./ref-refactor/analyze.py --diff ref-refactor/diffs/ctx_methods_v2.diff source
#./ref-refactor/analyze.py --diff ref-refactor/diffs/ctx_gizmo.diff source
#./ref-refactor/analyze.py --types=bContext source
./ref-refactor/analyze.py --const-only source intern/cycles
./ref-refactor/refactor.py intern/cycles
make format >/dev/null
