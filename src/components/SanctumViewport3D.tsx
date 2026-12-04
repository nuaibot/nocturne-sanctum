// ─── SanctumViewport3D — Full-bleed iframe + bidirectional postMessage bridge ──

import { useEffect, useRef, forwardRef, useImperativeHandle } from 'react';
import { Sanctum3DCommand, Sanctum3DEvent } from '../engine/ritualTypes';

export interface SanctumViewport3DHandle {
  sendCommand: (cmd: Omit<Sanctum3DCommand, 'type'>) => void;
}

interface SanctumViewport3DProps {
  onEvent: (evt: Sanctum3DEvent) => void;
}

const SanctumViewport3D = forwardRef<SanctumViewport3DHandle, SanctumViewport3DProps>(
  ({ onEvent }, ref) => {
    const iframeRef = useRef<HTMLIFrameElement>(null);

    // Expose a sendCommand handle to parent via ref
    useImperativeHandle(ref, () => ({
      sendCommand(cmd: Omit<Sanctum3DCommand, 'type'>) {
        const payload: Sanctum3DCommand = { type: 'SANCTUM_CMD', ...cmd };
        iframeRef.current?.contentWindow?.postMessage(payload, '*');
      },
    }));

    // Listen for messages FROM the 3D scene
    useEffect(() => {
      const handler = (ev: MessageEvent) => {
        if (
          ev.data &&
          typeof ev.data === 'object' &&
          ev.data.type === 'SANCTUM_3D_EVENT'
        ) {
          onEvent(ev.data as Sanctum3DEvent);
        }
      };
      window.addEventListener('message', handler);
      return () => window.removeEventListener('message', handler);
    }, [onEvent]);

    return (
      <iframe
        ref={iframeRef}
        src="./sanctum-3d/index.html"
        title="Nocturne Sanctum 3D Chamber"
        className="absolute inset-0 w-full h-full border-0"
        style={{ pointerEvents: 'auto' }}
        allow="autoplay"
        sandbox="allow-scripts allow-same-origin"
      />
    );
  },
);

SanctumViewport3D.displayName = 'SanctumViewport3D';
export default SanctumViewport3D;
