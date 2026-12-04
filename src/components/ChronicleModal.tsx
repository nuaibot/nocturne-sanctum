// ─── ChronicleModal — Copy / Download .md Session Chronicle ──────────────────

import { useEffect, useRef, useState } from 'react';
import { gsap } from 'gsap';
import { X, Copy, Download, Check } from 'lucide-react';
import { SanctumState } from '../engine/ritualTypes';
import { exportSessionChronicle } from '../engine/chronicleExporter';

interface ChronicleModalProps {
  state: SanctumState;
  onClose: () => void;
}

export default function ChronicleModal({ state, onClose }: ChronicleModalProps) {
  const overlayRef = useRef<HTMLDivElement>(null);
  const panelRef = useRef<HTMLDivElement>(null);
  const [copied, setCopied] = useState(false);

  const today = new Date().toISOString().slice(0, 10);
  const chronicle = exportSessionChronicle(state, today);

  // GSAP entrance
  useEffect(() => {
    if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) return;
    if (overlayRef.current) {
      gsap.fromTo(overlayRef.current, { opacity: 0 }, { opacity: 1, duration: 0.25, ease: 'power2.out' });
    }
    if (panelRef.current) {
      gsap.fromTo(
        panelRef.current,
        { y: 32, opacity: 0, scale: 0.97 },
        { y: 0, opacity: 1, scale: 1, duration: 0.4, ease: 'power3.out', delay: 0.05 },
      );
    }
  }, []);

  // Close on Escape
  useEffect(() => {
    const handler = (e: KeyboardEvent) => {
      if (e.key === 'Escape') onClose();
    };
    window.addEventListener('keydown', handler);
    return () => window.removeEventListener('keydown', handler);
  }, [onClose]);

  const handleCopy = async () => {
    try {
      await navigator.clipboard.writeText(chronicle);
      setCopied(true);
      setTimeout(() => setCopied(false), 2000);
    } catch {
      // fallback: select textarea
    }
  };

  const handleDownload = () => {
    const blob = new Blob([chronicle], { type: 'text/markdown;charset=utf-8' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `nocturne-chronicle-${today}.md`;
    a.click();
    URL.revokeObjectURL(url);
  };

  return (
    <div
      ref={overlayRef}
      className="fixed inset-0 z-50 flex items-center justify-center p-6 bg-black/70 backdrop-blur-sm"
      onClick={(e) => e.target === overlayRef.current && onClose()}
      aria-modal="true"
      role="dialog"
      aria-label="Session Chronicle"
    >
      <div
        ref={panelRef}
        className="w-full max-w-2xl max-h-[85vh] flex flex-col sanctum-glass rounded-2xl overflow-hidden"
      >
        {/* Header */}
        <div className="flex items-center justify-between px-6 py-4 border-b border-amber-500/15 flex-shrink-0">
          <div>
            <h2 className="font-display text-sm tracking-[0.18em] text-amber-200/90 uppercase">
              Session Chronicle
            </h2>
            <p className="text-[10px] text-amber-400/40 mt-0.5 font-mono">{today}</p>
          </div>

          <div className="flex items-center gap-2">
            {/* Copy button */}
            <button
              onClick={handleCopy}
              className={`flex items-center gap-1.5 px-3 py-1.5 rounded-lg border text-xs transition-all duration-200 ${
                copied
                  ? 'border-emerald-400/50 bg-emerald-400/10 text-emerald-300'
                  : 'border-amber-500/30 hover:border-amber-500/60 hover:bg-amber-500/10 text-amber-400/80'
              }`}
              aria-label="Copy chronicle to clipboard"
            >
              {copied ? (
                <Check className="w-3.5 h-3.5" strokeWidth={2} />
              ) : (
                <Copy className="w-3.5 h-3.5" strokeWidth={1.5} />
              )}
              {copied ? 'Copied!' : 'Copy'}
            </button>

            {/* Download button */}
            <button
              onClick={handleDownload}
              className="flex items-center gap-1.5 px-3 py-1.5 rounded-lg border border-amber-500/30 hover:border-amber-500/60 hover:bg-amber-500/10 text-amber-400/80 text-xs transition-all duration-200"
              aria-label="Download chronicle as markdown file"
            >
              <Download className="w-3.5 h-3.5" strokeWidth={1.5} />
              .md
            </button>

            {/* Close */}
            <button
              onClick={onClose}
              className="p-1.5 rounded-lg border border-zinc-600/30 hover:border-zinc-500/50 hover:bg-zinc-700/20 text-zinc-500 hover:text-zinc-300 transition-all duration-200"
              aria-label="Close chronicle modal"
            >
              <X className="w-4 h-4" strokeWidth={1.5} />
            </button>
          </div>
        </div>

        {/* Chronicle preview */}
        <div className="flex-1 overflow-y-auto sanctum-scroll p-6">
          <pre className="text-xs text-amber-100/70 font-mono leading-relaxed whitespace-pre-wrap break-words">
            {chronicle}
          </pre>
        </div>
      </div>
    </div>
  );
}
