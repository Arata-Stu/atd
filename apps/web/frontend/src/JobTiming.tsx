import { ACTIVE, formatJobDuration, jobDurationSeconds, jobStageTimings } from './job_status';
import type { Job } from './types';
import './job_history.css';

export function JobStageTiming({ timings }: { timings: NonNullable<Job['timings']> }) {
  if (!timings.length) return null;
  return <details className="job-stage-timing">
    <summary>工程別の所要時間</summary>
    <dl>
      {timings.map(({ label, seconds }, index) => <div key={`${index}:${label}`}>
        <dt>{label}</dt><dd>{formatJobDuration(seconds)}</dd>
      </div>)}
    </dl>
  </details>;
}

export function JobTiming({ job }: { job?: Job }) {
  if (!job) return null;
  const seconds = jobDurationSeconds(job);
  const timings = jobStageTimings(job.timings);
  const hasTotal = seconds !== null || !ACTIVE.has(job.status) && job.status !== 'orphaned';
  if (!hasTotal && !timings.length) return null;

  return <div className="job-timing">
    {hasTotal && <p>所要時間 <strong>{seconds === null ? '未計測' : formatJobDuration(seconds)}</strong></p>}
    <JobStageTiming timings={timings}/>
  </div>;
}
