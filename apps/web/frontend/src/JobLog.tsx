import { useEffect, useLayoutEffect, useRef, useState, type ReactNode } from 'react';
import { api } from './api';

type LogPage = { text: string; start: number; offset: number };
type CopyKind = 'errors' | 'full';

export function JobLog({ jobId, title, details, children }: { jobId: string; title: string; details?: ReactNode; children: ReactNode }) {
  const [log, setLog] = useState<LogPage | null>(null);
  const [following, setFollowing] = useState(true);
  const [loadingOlder, setLoadingOlder] = useState(false);
  const [error, setError] = useState('');
  const [copying, setCopying] = useState<CopyKind | null>(null);
  const [copyNotice, setCopyNotice] = useState('');
  const [manualCopy, setManualCopy] = useState<{ text: string; kind: CopyKind } | null>(null);
  const viewport = useRef<HTMLPreElement>(null);
  const end = useRef(0);
  const heightBeforePrepend = useRef<number | null>(null);
  const olderRequest = useRef<AbortController | null>(null);
  const copyRequest = useRef<AbortController | null>(null);
  const path = `jobs/${encodeURIComponent(jobId)}/log?tail=true`;

  useEffect(() => {
    if (!jobId || !following) return;
    const controller = new AbortController();
    let timer: ReturnType<typeof setTimeout>;
    async function poll() {
      try {
        const page = await api<LogPage>(`${path}&offset=${end.current}`, undefined, undefined, controller.signal);
        if (controller.signal.aborted) return;
        if (page.text || page.offset !== end.current || end.current === 0) {
          end.current = page.offset;
          setLog(page);
        }
        setError('');
      } catch (e) {
        if (!controller.signal.aborted) setError((e as Error).message);
      }
      if (!controller.signal.aborted) timer = setTimeout(poll, 1800);
    }
    void poll();
    return () => { controller.abort(); clearTimeout(timer); };
  }, [jobId, path, following]);

  useEffect(() => () => {
    olderRequest.current?.abort();
    copyRequest.current?.abort();
  }, []);

  async function copyLog(kind: CopyKind) {
    if (copyRequest.current) return;
    const controller = new AbortController();
    const { signal } = controller;
    const label = kind === 'full' ? 'ログ全体' : 'エラー内容';
    copyRequest.current = controller;
    setCopying(kind);
    setManualCopy(null);
    setCopyNotice('');
    try {
      let text: string;
      if (kind === 'full') {
        // Read backwards from the end observed at click time, even while new lines are appended.
        let page = await api<LogPage>(path, undefined, undefined, signal);
        const chunks = [page.text];
        while (page.start > 0) {
          const end = page.start;
          page = await api<LogPage>(`${path}&before=${end}`, undefined, undefined, signal);
          if (page.offset !== end || page.start >= end) {
            throw new Error('コピー中にログの内容が変わりました。もう一度お試しください。');
          }
          chunks.push(page.text);
        }
        text = chunks.reverse().join('');
      } else {
        const report = await api<{text: string}>(`jobs/${encodeURIComponent(jobId)}/error-report`, undefined, undefined, signal);
        text = report.text;
      }
      if (signal.aborted) return;
      if (!text) {
        setCopyNotice(kind === 'full' ? 'このジョブのログはまだありません。' : 'このジョブにエラーの記録はありません。');
        return;
      }
      try {
        await navigator.clipboard.writeText(text);
        if (!signal.aborted) setCopyNotice(`${label}をコピーしました。`);
      } catch {
        if (!signal.aborted) {
          setCopyNotice(`下の${label}を選択してコピーしてください。`);
          setManualCopy({ text, kind });
        }
      }
    } catch (error) {
      if (!signal.aborted) setCopyNotice(`${label}を取得できませんでした。${(error as Error).message}`);
    } finally {
      if (!signal.aborted) setCopying(null);
      copyRequest.current = null;
    }
  }

  useLayoutEffect(() => {
    const pre = viewport.current;
    if (!pre) return;
    if (following) pre.scrollTop = pre.scrollHeight;
    else if (heightBeforePrepend.current !== null) pre.scrollTop += pre.scrollHeight - heightBeforePrepend.current;
    heightBeforePrepend.current = null;
  }, [log, following]);

  function followLatest() {
    olderRequest.current?.abort();
    setFollowing(true);
  }

  async function loadOlder() {
    if (!log || log.start === 0 || olderRequest.current) return;
    const controller = new AbortController();
    olderRequest.current = controller;
    setLoadingOlder(true);
    try {
      const page = await api<LogPage>(`${path}&before=${log.start}`, undefined, undefined, controller.signal);
      if (controller.signal.aborted || !viewport.current) return;
      if (page.offset !== log.start) throw new Error('ログの内容が変わりました。「最新へ」で再読み込みしてください。');
      heightBeforePrepend.current = viewport.current.scrollHeight;
      setLog({ ...log, start: page.start, text: page.text + log.text });
      setError('');
    } catch (e) {
      if (!controller.signal.aborted) setError((e as Error).message);
    } finally {
      olderRequest.current = null;
      setLoadingOlder(false);
    }
  }

  return <div className="job-log">
    <div className="job-log-header">
      <strong>{title}</strong>
      <div className="job-log-actions">
        {children}
        {jobId && <>
          <button type="button" className="button small" disabled={copying !== null} onClick={() => void copyLog('errors')}>
            {copying === 'errors' ? 'エラーを取得中…' : 'エラーをコピー'}
          </button>
          <button type="button" className="button small" disabled={copying !== null} onClick={() => void copyLog('full')}>
            {copying === 'full' ? 'ログを取得中…' : 'ログをすべてコピー'}
          </button>
        </>}
        {!following && !!log?.start && <button className="button small" disabled={loadingOlder} onClick={loadOlder}>前のログを表示</button>}
        {jobId && <button className="button small" disabled={following} onClick={followLatest}>
          {following ? '自動追従中' : '最新へ'}
        </button>}
      </div>
    </div>
    {details}
    {error && <p className="inline-note" role="status">{error}</p>}
    {copyNotice && <p className="inline-note" role="status">{copyNotice}</p>}
    {manualCopy && <textarea aria-label={manualCopy.kind === 'full' ? 'コピー用の全ログ' : 'コピー用のエラー内容'}
      readOnly rows={3} value={manualCopy.text}
      autoFocus onFocus={event => event.currentTarget.select()}/>}
    <pre ref={viewport} tabIndex={0} aria-label="実行ログ" onScroll={event => {
      const pre = event.currentTarget;
      if (pre.scrollHeight - pre.clientHeight - pre.scrollTop <= 2) followLatest();
      else setFollowing(false);
    }}>{log?.text || 'ログはまだありません。'}</pre>
  </div>;
}
