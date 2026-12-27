# 이 스크립트가 하던 일은 packaging/publish_github.py 로 옮겼습니다 (윈도우와 리눅스에서 같이 씀).
# 쓰는 법: python packaging\publish_github.py --help
python "$PSScriptRoot\publish_github.py" @args
exit $LASTEXITCODE
