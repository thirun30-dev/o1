import React, { useCallback, useEffect, useRef, useState } from 'react';
import { Ear, Mic, MicOff, Radio, Send, Volume2, VolumeX, Minus } from 'lucide-react';
import OptimusBadge3D from './OptimusBadge3D';
import rosConnection from '../ros/rosConnection';

// Spellings browsers commonly produce for "Optimus" (mirrors optimus_voice's
// intent_parser.WAKE_WORDS; "optimal" is deliberately excluded).
const WAKE = /\b(optimus|optimas|optimist|optimums|optimum)\b[\s,.]*/i;
const ARM_WINDOW_MS = 6000;

const QUICK_COMMANDS = [
  { label: 'Where are you?', command: 'where are you' },
  { label: 'Go home', command: 'go home' },
  { label: 'Start patrol', command: 'start auto navigation' },
  { label: 'List places', command: 'what places can you go' },
  { label: 'Battery', command: 'battery' },
];

const RecognitionCtor = typeof window !== 'undefined'
  ? (window.SpeechRecognition || window.webkitSpeechRecognition)
  : null;

function speakReply(text, onSpeaking) {
  if (typeof window === 'undefined' || !window.speechSynthesis) return;
  const utterance = new SpeechSynthesisUtterance(text);
  utterance.onstart = () => onSpeaking?.(true);
  utterance.onend = () => onSpeaking?.(false);
  utterance.onerror = () => onSpeaking?.(false);
  const voices = window.speechSynthesis.getVoices();
  utterance.voice = voices.find((v) => /male|daniel|david|google uk english male/i.test(v.name)) || voices[0];
  utterance.pitch = 0.3;
  utterance.rate = 0.88;
  window.speechSynthesis.cancel();
  window.speechSynthesis.speak(utterance);
}

function stripWakeWord(text) {
  const match = text.match(WAKE);
  if (!match) return { woke: false, rest: text.trim() };
  return { woke: true, rest: text.slice(match.index + match[0].length).trim() };
}

/**
 * Optimus voice assistant: a chat docked in the bottom-right corner, opened
 * from the floating 3D Optimus badge, talking to the optimus_voice node.
 *
 * - Push-to-talk: one spoken command, no wake word needed (Ctrl + , or the mic button).
 * - Hands-free: listens continuously; only speech after "Optimus" is sent.
 * - Typed commands and quick buttons always work, even without speech support.
 *
 * `listenRequest` is a counter: each increment (the Ctrl + , shortcut) starts push-to-talk.
 */
export default function VoiceCommandModal({ isOpen, onClose, onOpen, connected, listenRequest }) {
  const [mode, setMode] = useState('idle'); // idle | push | handsfree
  const [armed, setArmed] = useState(false);
  const [interim, setInterim] = useState('');
  const [typed, setTyped] = useState('');
  const [log, setLog] = useState([]);
  const [robotState, setRobotState] = useState('unknown');
  const [nodeOnline, setNodeOnline] = useState(null);
  const [micError, setMicError] = useState('');
  const [speaking, setSpeaking] = useState(false);
  const [unread, setUnread] = useState(0);
  const openRef = useRef(isOpen);
  openRef.current = isOpen;
  const [speakReplies, setSpeakReplies] = useState(() => {
    try {
      return localStorage.getItem('optimus_voice_speak') === '1';
    } catch (_) {
      return false;
    }
  });

  const recognitionRef = useRef(null);
  const armTimerRef = useRef(null);
  const speakRef = useRef(speakReplies);
  const inputRef = useRef(null);
  const logEndRef = useRef(null);
  speakRef.current = speakReplies;

  const push = useCallback((who, text) => {
    setLog((prev) => [...prev.slice(-60), { who, text, time: new Date().toLocaleTimeString() }]);
  }, []);

  const send = useCallback((text) => {
    const command = String(text || '').trim();
    if (!command) return;
    push('YOU', command);
    if (!rosConnection.sendVoiceCommand(command)) {
      push('SYSTEM', 'Not sent: the dashboard is not connected to the robot.');
    }
  }, [push]);

  const disarm = useCallback(() => {
    clearTimeout(armTimerRef.current);
    armTimerRef.current = null;
    setArmed(false);
  }, []);

  const stopListening = useCallback(() => {
    const recognition = recognitionRef.current;
    recognitionRef.current = null;
    if (recognition) {
      try {
        recognition.abort();
      } catch (_) {}
    }
    disarm();
    setInterim('');
    setMode('idle');
  }, [disarm]);

  const startListening = useCallback((nextMode) => {
    if (!RecognitionCtor) {
      setMicError('Speech recognition needs Chrome or Edge. Typed commands still work.');
      return;
    }
    stopListening();
    setMicError('');

    const recognition = new RecognitionCtor();
    recognition.lang = navigator.language?.startsWith('en') ? navigator.language : 'en-IN';
    recognition.continuous = nextMode === 'handsfree';
    recognition.interimResults = true;

    recognition.onresult = (event) => {
      let partial = '';
      for (let i = event.resultIndex; i < event.results.length; i += 1) {
        const result = event.results[i];
        const said = result[0].transcript.trim();
        if (!result.isFinal) {
          partial += `${said} `;
          continue;
        }
        const { woke, rest } = stripWakeWord(said);
        if (nextMode === 'push') {
          // Push-to-talk: the operator asked to be heard, no wake word needed.
          send(rest || said);
        } else if (woke && rest) {
          disarm();
          send(rest);
        } else if (woke) {
          push('OPTIMUS', 'Listening...');
          clearTimeout(armTimerRef.current);
          armTimerRef.current = setTimeout(disarm, ARM_WINDOW_MS);
          setArmed(true);
        } else if (armTimerRef.current) {
          disarm();
          send(said);
        }
      }
      setInterim(partial.trim());
    };

    recognition.onerror = (event) => {
      if (event.error === 'no-speech' || event.error === 'aborted') return;
      const reasons = {
        'not-allowed': 'Microphone blocked. Allow mic access; browsers only allow it on https:// or localhost.',
        'service-not-allowed': 'Speech service not allowed on this page (needs https:// or localhost).',
        'audio-capture': 'No microphone found.',
        network: 'Speech recognition needs an internet connection in this browser.',
      };
      setMicError(reasons[event.error] || `Speech recognition error: ${event.error}`);
      recognitionRef.current = null;
      setMode('idle');
    };

    recognition.onend = () => {
      if (recognitionRef.current !== recognition) return;
      if (nextMode === 'handsfree') {
        // Browsers end continuous sessions after silence; keep listening.
        try {
          recognition.start();
          return;
        } catch (_) {}
      }
      recognitionRef.current = null;
      setInterim('');
      setMode('idle');
    };

    recognitionRef.current = recognition;
    try {
      recognition.start();
      setMode(nextMode);
    } catch (err) {
      recognitionRef.current = null;
      setMicError(`Could not start the microphone: ${err.message}`);
    }
  }, [disarm, push, send, stopListening]);

  // Robot replies and state from optimus_voice.
  useEffect(() => {
    const onResponse = (text) => {
      push('OPTIMUS', text);
      if (!openRef.current) setUnread((n) => n + 1);
      if (speakRef.current) speakReply(text, setSpeaking);
    };
    const onState = (state) => {
      setRobotState(state);
      setNodeOnline(true);
    };
    rosConnection.on('voiceResponse', onResponse);
    rosConnection.on('voiceState', onState);
    return () => {
      rosConnection.off('voiceResponse', onResponse);
      rosConnection.off('voiceState', onState);
    };
  }, [push]);

  // Check that the voice node is actually running whenever the panel opens.
  useEffect(() => {
    if (!isOpen) return undefined;
    let cancelled = false;
    if (!connected) {
      setNodeOnline(null);
      return undefined;
    }
    rosConnection.isVoiceNodeOnline().then((online) => {
      if (!cancelled) setNodeOnline(online);
    });
    return () => {
      cancelled = true;
    };
  }, [isOpen, connected]);

  // Ctrl + , (listenRequest increments) starts push-to-talk.
  useEffect(() => {
    if (isOpen && listenRequest > 0) startListening('push');
    // Only react to new shortcut presses, not to startListening identity changes.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [listenRequest]);

  // Closing the panel always releases the microphone; opening it clears unread.
  useEffect(() => {
    if (!isOpen) stopListening();
    else setUnread(0);
  }, [isOpen, stopListening]);

  useEffect(() => () => stopListening(), [stopListening]);

  // Esc closes the panel.
  useEffect(() => {
    if (!isOpen) return undefined;
    const onKey = (e) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        onClose();
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [isOpen, onClose]);

  useEffect(() => {
    logEndRef.current?.scrollIntoView({ block: 'nearest' });
  }, [log, interim]);

  useEffect(() => {
    try {
      localStorage.setItem('optimus_voice_speak', speakReplies ? '1' : '0');
    } catch (_) {}
    if (!speakReplies && typeof window !== 'undefined') window.speechSynthesis?.cancel();
  }, [speakReplies]);

  const listening = mode !== 'idle';
  const statusText = !connected
    ? 'Robot disconnected'
    : nodeOnline === false
      ? 'Voice node offline'
      : armed
        ? 'Say your command'
        : mode === 'push'
          ? 'Listening...'
          : mode === 'handsfree'
            ? 'Waiting for "Optimus"'
            : robotState.startsWith('executing')
              ? `Working: ${robotState.split(':')[1] || ''}`
              : 'Ready';
  const badgeState = !connected
    ? 'offline'
    : listening || armed || robotState === 'listening'
      ? 'listening'
      : robotState.startsWith('executing')
        ? 'working'
        : speaking
          ? 'speaking'
          : 'idle';

  return (
    <>
      {/* Docked chat window */}
      {isOpen && (
        <section
          className="oc-chat-in fixed z-[60] font-mono text-white flex flex-col overflow-hidden rounded-3xl border border-slate-700/80 bg-slate-900/95 backdrop-blur-xl shadow-[0_24px_60px_-12px_rgba(0,0,0,0.75)]
            inset-x-2 bottom-[148px] max-h-[calc(100dvh-220px)]
            sm:inset-x-auto sm:right-4 sm:w-[400px]
            xl:right-6 xl:bottom-[112px] xl:max-h-[min(660px,calc(100dvh-150px))]"
          role="dialog"
          aria-label="Optimus voice assistant"
        >
          {/* Header */}
          <div className="relative px-4 py-3 border-b border-slate-800 flex items-center justify-between gap-3 bg-gradient-to-r from-orange-950/70 via-slate-950 to-sky-950/70">
            <div className="flex items-center gap-3 min-w-0">
              <OptimusBadge3D size={40} state={badgeState} />
              <div className="min-w-0">
                <h2 className="oc-wordmark text-sm font-black tracking-[0.18em]">OPTIMUS</h2>
                <p className={`text-[10px] truncate flex items-center gap-1.5 ${
                  !connected || nodeOnline === false ? 'text-red-400' : listening ? 'text-emerald-400' : 'text-slate-400'
                }`}>
                  <span className={`h-1.5 w-1.5 rounded-full ${
                    !connected || nodeOnline === false ? 'bg-red-500' : listening ? 'bg-emerald-400 animate-pulse' : 'bg-sky-400'
                  }`} />
                  {statusText}
                </p>
              </div>
            </div>
            <div className="flex items-center gap-1">
              <button
                onClick={() => setSpeakReplies((v) => !v)}
                className={`p-2 rounded-xl transition-colors cursor-pointer ${speakReplies ? 'text-sky-300 bg-sky-900/50' : 'text-slate-400 hover:text-white hover:bg-slate-800'}`}
                title={speakReplies ? 'Spoken replies on' : 'Speak replies in this browser'}
                aria-pressed={speakReplies}
                aria-label="Speak replies"
              >
                {speakReplies ? <Volume2 className="w-4 h-4" /> : <VolumeX className="w-4 h-4" />}
              </button>
              <button
                onClick={onClose}
                className="p-2 rounded-xl text-slate-400 hover:text-white hover:bg-slate-800 transition-colors cursor-pointer"
                title="Minimise (Esc)"
                aria-label="Minimise voice assistant"
              >
                <Minus className="w-4 h-4" />
              </button>
            </div>
            <div className="absolute left-0 right-0 bottom-0 h-px bg-gradient-to-r from-orange-500 via-slate-300 to-sky-500 opacity-70" />
          </div>

          {/* Conversation */}
          <div className="flex-1 min-h-[180px] overflow-y-auto px-3.5 py-3 space-y-2.5 text-[12px] leading-relaxed">
            {log.length === 0 && (
              <div className="flex gap-2 items-end">
                <div className="shrink-0 w-6 h-6 rounded-full bg-slate-800 border border-slate-700 flex items-center justify-center">
                  <Radio className="w-3 h-3 text-sky-400" />
                </div>
                <div className="max-w-[85%] rounded-2xl rounded-bl-md bg-slate-800/90 border border-slate-700 px-3 py-2 text-slate-200">
                  Hi, I&apos;m Optimus. Tap the mic and talk, or type. Try “go to the storage rack”, “turn left 90 degrees”, or “stop”.
                </div>
              </div>
            )}
            {log.map((entry, i) => {
              if (entry.who === 'SYSTEM') {
                return (
                  <div key={i} className="text-center text-[10px] text-amber-300/90 px-4">{entry.text}</div>
                );
              }
              const mine = entry.who === 'YOU';
              return (
                <div key={i} className={`flex gap-2 items-end ${mine ? 'justify-end' : ''}`}>
                  {!mine && (
                    <div className="shrink-0 w-6 h-6 rounded-full bg-slate-800 border border-sky-500/40 flex items-center justify-center text-[9px] font-black text-sky-300">O</div>
                  )}
                  <div className={`max-w-[80%] rounded-2xl px-3 py-2 ${
                    mine
                      ? 'rounded-br-md bg-gradient-to-br from-orange-500 to-orange-700 text-white'
                      : 'rounded-bl-md bg-slate-800/90 border border-sky-500/25 text-slate-100'
                  }`}>
                    <div>{entry.text}</div>
                    <div className={`text-[9px] mt-0.5 ${mine ? 'text-white/70 text-right' : 'text-slate-400'}`}>{entry.time}</div>
                  </div>
                </div>
              );
            })}
            {interim && (
              <div className="flex justify-end">
                <div className="max-w-[80%] rounded-2xl rounded-br-md border border-dashed border-orange-400/60 px-3 py-2 text-orange-200 italic">
                  {interim}…
                </div>
              </div>
            )}
            <div ref={logEndRef} />
          </div>

          {nodeOnline === false && connected && (
            <div className="mx-3 mb-2 text-[10px] rounded-xl border border-red-800 bg-red-950/60 text-red-200 px-3 py-2">
              optimus_voice is not running, so commands are not executed. Start it with{' '}
              <code className="text-red-100">bringup.launch.py use_voice:=true</code>.
            </div>
          )}
          {micError && (
            <div className="mx-3 mb-2 text-[10px] rounded-xl border border-amber-800 bg-amber-950/60 text-amber-200 px-3 py-2">
              {micError}
            </div>
          )}

          {/* Quick commands */}
          <div className="px-3 pb-2 flex gap-1.5 overflow-x-auto no-scrollbar">
            <button
              onClick={() => send('stop')}
              className="shrink-0 px-2.5 py-1 rounded-full bg-red-700 hover:bg-red-600 border border-red-500/50 text-[10px] font-extrabold text-white cursor-pointer active:scale-95"
            >
              STOP
            </button>
            {QUICK_COMMANDS.map(({ label, command }) => (
              <button
                key={command}
                onClick={() => send(command)}
                className="shrink-0 px-2.5 py-1 rounded-full bg-slate-800 hover:bg-slate-700 border border-slate-700 text-[10px] font-bold text-slate-200 cursor-pointer active:scale-95"
              >
                {label}
              </button>
            ))}
          </div>

          {/* Composer: hands-free, text, mic */}
          <form
            onSubmit={(e) => {
              e.preventDefault();
              send(typed);
              setTyped('');
            }}
            className="flex items-center gap-2 px-3 py-3 border-t border-slate-800 bg-slate-950/80"
          >
            <button
              type="button"
              onClick={() => (mode === 'handsfree' ? stopListening() : startListening('handsfree'))}
              disabled={!RecognitionCtor}
              className={`shrink-0 p-2 rounded-xl border transition-all cursor-pointer disabled:opacity-40 disabled:cursor-not-allowed ${
                mode === 'handsfree'
                  ? 'bg-emerald-900/70 border-emerald-600 text-emerald-200'
                  : 'bg-slate-800 border-slate-700 text-slate-300 hover:text-white'
              }`}
              title={mode === 'handsfree' ? 'Hands-free on: say "Optimus, ..."' : 'Hands-free: listen for "Optimus, ..."'}
              aria-pressed={mode === 'handsfree'}
              aria-label="Hands-free listening"
            >
              <Ear className="w-4 h-4" />
            </button>
            <input
              ref={inputRef}
              value={typed}
              onChange={(e) => setTyped(e.target.value)}
              placeholder="Message Optimus…"
              className="flex-1 min-w-0 bg-slate-900 border border-slate-700 rounded-xl px-3 py-2 text-xs text-white placeholder:text-slate-500 outline-none focus:border-orange-500"
              aria-label="Type a command"
            />
            {typed.trim() ? (
              <button
                type="submit"
                className="shrink-0 p-2.5 rounded-xl bg-orange-500 hover:bg-orange-400 text-white cursor-pointer active:scale-95"
                aria-label="Send"
              >
                <Send className="w-4 h-4" />
              </button>
            ) : (
              <button
                type="button"
                onClick={() => (listening ? stopListening() : startListening('push'))}
                disabled={!RecognitionCtor}
                className={`relative shrink-0 p-2.5 rounded-xl text-white cursor-pointer disabled:opacity-40 disabled:cursor-not-allowed active:scale-95 ${
                  listening ? 'bg-red-600' : 'bg-orange-500 hover:bg-orange-400'
                }`}
                title={listening ? 'Stop listening' : 'Speak one command (Ctrl + ,)'}
                aria-label={listening ? 'Stop listening' : 'Speak one command'}
              >
                {listening && <span className="absolute inset-0 rounded-xl border-2 border-red-300 animate-ping" />}
                {listening ? <MicOff className="w-4 h-4" /> : <Mic className="w-4 h-4" />}
              </button>
            )}
          </form>
        </section>
      )}

      {/* Floating 3D launcher (bottom-right; above the phone bottom bar) */}
      <button
        onClick={isOpen ? onClose : onOpen}
        className="group fixed z-[60] right-3 bottom-[76px] xl:right-6 xl:bottom-6 w-[68px] h-[68px] xl:w-[76px] xl:h-[76px] rounded-full flex items-center justify-center cursor-pointer
          bg-[radial-gradient(circle_at_35%_30%,#1b2a4d_0%,#0c1426_55%,#050a18_100%)] border border-slate-600/70 shadow-[0_12px_30px_-8px_rgba(0,0,0,0.8)]
          hover:border-slate-400/80 transition-colors"
        title={isOpen ? 'Minimise Optimus (Esc)' : 'Talk to Optimus (Ctrl + ,)'}
        aria-label={isOpen ? 'Minimise Optimus voice assistant' : 'Open Optimus voice assistant'}
        aria-expanded={isOpen}
      >
        <span className="absolute inset-0 rounded-full p-[2px] bg-[conic-gradient(from_180deg,#e11d2e,#c0c9d6,#2f6bff,#c0c9d6,#e11d2e)] opacity-80 [mask:linear-gradient(#000_0_0)_content-box_exclude,linear-gradient(#000_0_0)]" />
        <OptimusBadge3D size={46} state={badgeState} />
        {isOpen ? null : unread > 0 ? (
          <span className="absolute -top-1 -right-1 min-w-5 h-5 px-1 rounded-full bg-orange-500 border-2 border-slate-950 text-[10px] font-black text-white flex items-center justify-center">
            {unread}
          </span>
        ) : listening ? (
          <span className="absolute -top-0.5 -right-0.5 w-3.5 h-3.5 rounded-full bg-red-500 border-2 border-slate-950 animate-pulse" />
        ) : null}
        {!isOpen && (
          <span className="pointer-events-none absolute right-full mr-3 whitespace-nowrap rounded-lg bg-slate-900/95 border border-slate-700 px-2 py-1 text-[10px] font-mono font-bold text-slate-200 opacity-0 group-hover:opacity-100 transition-opacity hidden sm:block">
            Talk to Optimus · Ctrl + ,
          </span>
        )}
      </button>
    </>
  );
}
