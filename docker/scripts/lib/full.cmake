# 車載ビルドと同じ workspace でオフライン処理とテストを再び有効にする。
set(ATD_BUILD_OFFLINE_TOOLS ON CACHE BOOL "Build ATD offline tools" FORCE)
set(BUILD_TESTING ON CACHE BOOL "Build tests" FORCE)
