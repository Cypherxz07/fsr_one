/**
 * Multimodal HRI Audio Cues (Web Audio chimes + Web Speech API TTS).
 * Works 100% offline in modern browsers. Respects user mute toggle.
 */
(function (global) {
  'use strict';

  class AudioCues {
    constructor() {
      this.muted = false;
      this._ctx = null;
    }

    _getCtx() {
      if (!this._ctx) {
        const Ctx = window.AudioContext || window.webkitAudioContext;
        if (Ctx) this._ctx = new Ctx();
      }
      if (this._ctx && this._ctx.state === 'suspended') {
        this._ctx.resume().catch(() => {});
      }
      return this._ctx;
    }

    setMuted(muted) {
      this.muted = Boolean(muted);
      if (this.muted && 'speechSynthesis' in window) {
        window.speechSynthesis.cancel();
      }
    }

    toggleMute() {
      this.setMuted(!this.muted);
      return this.muted;
    }

    _tone(freq, startOffset, duration, gainPeak = 0.12, type = 'sine') {
      if (this.muted) return;
      const ctx = this._getCtx();
      if (!ctx) return;

      const now = ctx.currentTime + startOffset;
      const osc = ctx.createOscillator();
      const gain = ctx.createGain();

      osc.type = type;
      osc.frequency.setValueAtTime(freq, now);

      gain.gain.setValueAtTime(0.0001, now);
      gain.gain.exponentialRampToValueAtTime(gainPeak, now + 0.02);
      gain.gain.exponentialRampToValueAtTime(0.0001, now + duration);

      osc.connect(gain);
      gain.connect(ctx.destination);
      osc.start(now);
      osc.stop(now + duration + 0.02);
    }

    chimeArrival() {
      // Pleasant ascending triad (C5 -> E5 -> G5)
      this._tone(523.25, 0.00, 0.22, 0.14);
      this._tone(659.25, 0.12, 0.24, 0.14);
      this._tone(783.99, 0.24, 0.42, 0.16);
    }

    chimeNewOrder() {
      // Crisp two-tone bell for kitchen staff
      this._tone(880.0, 0.00, 0.16, 0.12);
      this._tone(1174.66, 0.14, 0.30, 0.12);
    }

    chimeBlocked() {
      // Gentle two-pulse attention cue (non-alarming)
      this._tone(440.0, 0.00, 0.15, 0.10, 'triangle');
      this._tone(370.0, 0.18, 0.20, 0.10, 'triangle');
    }

    speak(text) {
      if (this.muted || !('speechSynthesis' in window) || !text) return;
      try {
        window.speechSynthesis.cancel();
        const utter = new SpeechSynthesisUtterance(text);
        utter.rate = 1.02;
        utter.pitch = 1.05;
        window.speechSynthesis.speak(utter);
      } catch {
        // Ignore TTS errors on headless/unsupported browsers
      }
    }
  }

  global.AudioCues = AudioCues;
})(window);

