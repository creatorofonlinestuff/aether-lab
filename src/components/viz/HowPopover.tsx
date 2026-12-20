import { Sigma } from 'lucide-react';
import { Popover, PopoverContent, PopoverTrigger } from '../ui/popover';

interface HowPopoverProps {
  title: string;
  formula: string;
  steps: string[];
}

export function HowPopover({ title, formula, steps }: HowPopoverProps) {
  return (
    <Popover>
      <PopoverTrigger asChild>
        <button className="how-trigger" aria-label={`How ${title} is calculated`}>
          <Sigma size={10} />
          HOW THIS IS CALCULATED
        </button>
      </PopoverTrigger>
      <PopoverContent className="how-popover">
        <div className="how-head">
          <span className="how-title">{title}</span>
          <span className="how-tag">DERIVATION</span>
        </div>
        <pre className="how-formula">{formula}</pre>
        <ol className="how-steps">
          {steps.map((step) => (
            <li key={step}>{step}</li>
          ))}
        </ol>
      </PopoverContent>
    </Popover>
  );
}
