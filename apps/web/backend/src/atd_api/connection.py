"""Jetson の接続先・保存パスの共通検査。"""
import re
import unicodedata


DEFAULT_CONNECTION = dict(host='', user='atd', port=22, bridge_port=8790,
                          record_root='/home/atd/workspaces/atd/data/record/rosbags',
                          map_root='/home/atd/workspaces/atd/data/results/maps')


def connection(raw):
    p = dict(raw)
    if not isinstance(p.get('user'), str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_-]{0,63}', p['user']):
        raise ValueError('SSH ユーザー名を設定してください')
    if not isinstance(p.get('host'), str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9.-]{0,252}', p['host']):
        raise ValueError('SSH ホスト名または IPv4 を設定してください')
    if type(p.get('port')) is not int or not 1 <= p['port'] <= 65535:
        raise ValueError('SSH port が不正です')
    if 'bridge_port' in p and (type(p['bridge_port']) is not int or not 1024 <= p['bridge_port'] <= 65535):
        raise ValueError('bridge port は1024〜65535で指定してください')
    for key in ('record_root', 'map_root'):
        p[key] = data_path(p.get(key), absolute=True).rstrip('/')
    return p


def data_path(value, *, absolute=False):
    # OpenSSH 9 の SCP (SFTP 既定) へ単一 argv として渡す。shell 用の引用は加えない。
    # Unicode と空白を保持し、展開・制御・相対脱出につながる文字だけを拒否する。
    if not isinstance(value, str):
        raise ValueError('データパスは文字列で指定してください')
    forbidden = set('\\\'"`$;&|<>(){}[]*?!~')
    if any(unicodedata.category(char).startswith('C') or char in forbidden for char in value):
        raise ValueError('データパスに制御文字・shell 展開文字・wildcard は使えません')
    if '..' in value.split('/') or (not absolute and value.startswith('-')):
        raise ValueError('データパスに .. や先頭の option は使えません')
    if absolute:
        if not value.startswith('/') or not value.strip('/'):
            raise ValueError('Jetson の保存先は root 以外の絶対パスで指定してください')
    elif value.startswith('/'):
        raise ValueError('転送元は保存先からの相対パスで指定してください')
    return value
