# 切替前のキャッシュを更新する。後続の -D による個別指定は優先する。
set(ATD_BUILD_OFFLINE_TOOLS OFF CACHE BOOL "Build ATD offline tools" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "Build tests" FORCE)
