import { Slider } from './slider';

interface SliderFieldProps {
  label: string;
  value: number;
  min: number;
  max: number;
  step: number;
  unit: string;
  onChange: (value: number) => void;
  format?: (value: number) => string;
}

export function SliderField({ label, value, min, max, step, unit, onChange, format }: SliderFieldProps) {
  const digits = step < 0.1 ? 2 : step < 1 ? 1 : 0;
  return (
    <div className="slider-row">
      <div className="slider-head">
        <span>{label}</span>
        <b className="num">
          {format ? format(value) : value.toFixed(digits)} {unit}
        </b>
      </div>
      <Slider
        min={min}
        max={max}
        step={step}
        value={[value]}
        onValueChange={([next]) => onChange(next)}
        aria-label={label}
      />
    </div>
  );
}
