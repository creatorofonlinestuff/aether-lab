import type { ReactNode } from 'react';

interface PanelProps {
  title: string;
  meta?: ReactNode;
  className?: string;
  children: ReactNode;
}

export function Panel({ title, meta, className, children }: PanelProps) {
  return (
    <section className={`panel ${className ?? ''}`}>
      <div className="panel-head">
        <span className="panel-title">{title}</span>
        {meta !== undefined && <span className="panel-meta">{meta}</span>}
      </div>
      <div className="panel-body">{children}</div>
    </section>
  );
}
