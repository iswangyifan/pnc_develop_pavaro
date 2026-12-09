import { useLayoutEffect, useRef, useState } from "react";

/** One viewBox unit per CSS pixel: text and markers must not stretch with width. */
export function usePlotWidth() {
  const ref = useRef<SVGSVGElement | null>(null);
  const [width, setWidth] = useState(1000);
  useLayoutEffect(() => {
    const node = ref.current;
    if (!node) return;
    const measure = () => {
      const next = node.getBoundingClientRect().width;
      if (next > 0) setWidth(previous => Math.abs(previous - next) > .1 ? next : previous);
    };
    measure();
    const observer = new ResizeObserver(measure);
    observer.observe(node);
    return () => observer.disconnect();
  }, []);
  return { ref, width };
}
