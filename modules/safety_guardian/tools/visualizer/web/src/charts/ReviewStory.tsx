import type { ReviewChapter } from "./reviewStory";

export function ReviewStory({ chapters, active, onSelect, compact = false }: {
  chapters: ReviewChapter[]; active: string | null; onSelect: (chapter: ReviewChapter) => void;
  compact?: boolean;
}) {
  if (!chapters.length) return null;
  return <nav className={`review-story${compact ? " compact" : ""}`} aria-label="接管事件三段回看">
    {chapters.map((chapter, i) => <button type="button" key={chapter.id}
      className={`review-story-step ${active === chapter.id ? "active" : ""}`}
      aria-pressed={active === chapter.id} disabled={!chapter.available} onClick={() => onSelect(chapter)}>
      <span className="review-story-title"><span className="review-story-number">{i + 1}</span>{chapter.title}</span>
      <span className="review-story-summary">{chapter.summary}</span>
      <span className="review-story-action">{chapter.available ? "定位这一段" : "本段数据不足"}</span>
    </button>)}
  </nav>;
}
