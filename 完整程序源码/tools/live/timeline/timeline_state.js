/**
 * timeline_state.js
 *
 * Dependency-free UMD module providing playback state for a growing live
 * timeline, plus a helper that extracts a "no future poses" trajectory prefix.
 *
 * Exposes { TimelineState, prefixAtTime }:
 *   - Node / CommonJS: require('./timeline_state.js')
 *   - Browser:         globalThis.IireTimelineState
 */

(function (root, factory) {
  'use strict';
  var api = factory();
  if (typeof module === 'object' && module && typeof module.exports === 'object') {
    module.exports = api;
  } else {
    root.IireTimelineState = api;
  }
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  /** Tolerance used when comparing timestamps (handles float quantization). */
  var EPSILON = 1e-6;

  function isFiniteNumber(value) {
    return typeof value === 'number' && Number.isFinite(value);
  }

  /**
   * Shallow-copies one entry so the caller's object is neither mutated nor
   * retained by reference.
   */
  function copyEntry(entry) {
    var copy = {};
    for (var key in entry) {
      if (Object.prototype.hasOwnProperty.call(entry, key)) {
        copy[key] = entry[key];
      }
    }
    return copy;
  }

  /**
   * Validates an entries array and returns a deep-enough copy of it.
   * Throws on anything that is not a well-formed monotonic history.
   */
  function validateAndCopy(entries) {
    if (!Array.isArray(entries)) {
      throw new TypeError('TimelineState.update: entries must be an array');
    }

    var copy = new Array(entries.length);
    var seenIds = new Set();
    var previousTime = -Infinity;

    for (var i = 0; i < entries.length; i++) {
      var entry = entries[i];
      if (entry === null || typeof entry !== 'object' || Array.isArray(entry)) {
        throw new TypeError('TimelineState.update: entry ' + i + ' must be an object');
      }

      if (!isFiniteNumber(entry.id)) {
        throw new TypeError('TimelineState.update: entry ' + i + ' has a non-finite id');
      }
      if (seenIds.has(entry.id)) {
        throw new Error('TimelineState.update: duplicate id ' + entry.id);
      }
      seenIds.add(entry.id);

      if (!isFiniteNumber(entry.t_s)) {
        throw new TypeError('TimelineState.update: entry ' + i + ' has a non-finite t_s');
      }
      if (entry.t_s < previousTime) {
        throw new Error('TimelineState.update: t_s must be nondecreasing at index ' + i);
      }
      previousTime = entry.t_s;

      copy[i] = copyEntry(entry);
    }

    return copy;
  }

  /**
   * Playback state over a monotonically growing list of history entries.
   *
   * Invariants:
   *   - `follow === true`  -> selection tracks the newest entry.
   *   - `follow === false` -> selection is frozen on a historical entry and is
   *                           unaffected by new live entries, unless it expires
   *                           out of the retained window (then it clamps to the
   *                           earliest retained entry).
   */
  function TimelineState() {
    this._entries = [];
    this._follow = true;
    this._index = -1;
    this._selectedId = null;
  }

  Object.defineProperties(TimelineState.prototype, {
    /** Frozen copy of the current history (do not mutate). */
    entries: {
      get: function () {
        return this._entries;
      },
    },
    /** Number of retained entries. */
    length: {
      get: function () {
        return this._entries.length;
      },
    },
    /** True while the selection tracks the newest entry. */
    follow: {
      get: function () {
        return this._follow;
      },
    },
    /** Index of the selected entry, or -1 when history is empty. */
    index: {
      get: function () {
        return this._index;
      },
    },
    /** The selected entry, or null when history is empty. */
    selected: {
      get: function () {
        if (this._index < 0 || this._index >= this._entries.length) {
          return null;
        }
        return this._entries[this._index];
      },
    },
  });

  /**
   * Replaces the history with `entries`.
   * Throws (leaving prior state untouched) if validation fails.
   */
  TimelineState.prototype.update = function (entries) {
    // Validate fully before touching any state, so a rejected update is a no-op.
    var next = validateAndCopy(entries);
    var previousSelectedId = this._selectedId;

    this._entries = next;

    if (next.length === 0) {
      this._index = -1;
      this._selectedId = null;
      // Follow mode is retained; an empty history has nothing to follow.
      return this;
    }

    if (this._follow) {
      this._index = next.length - 1;
      this._selectedId = next[this._index].id;
      return this;
    }

    if (previousSelectedId !== null) {
      for (var i = 0; i < next.length; i++) {
        if (next[i].id === previousSelectedId) {
          this._index = i;
          this._selectedId = previousSelectedId;
          return this;
        }
      }
    }

    // Frozen selection expired out of the retained window: clamp to the
    // earliest retained entry and remain frozen (never silently go live).
    this._index = 0;
    this._selectedId = next[0].id;
    return this;
  };

  /**
   * Selects an entry by index, clamping into range, and freezes follow mode.
   */
  TimelineState.prototype.selectIndex = function (index) {
    if (!isFiniteNumber(index) || Math.floor(index) !== index) {
      throw new TypeError('TimelineState.selectIndex: index must be a finite integer');
    }
    if (this._entries.length === 0) {
      this._follow = false;
      this._index = -1;
      this._selectedId = null;
      return this;
    }

    var clamped = Math.min(Math.max(index, 0), this._entries.length - 1);
    this._follow = false;
    this._index = clamped;
    this._selectedId = this._entries[clamped].id;
    return this;
  };

  /** Resumes following the newest entry. */
  TimelineState.prototype.goLive = function () {
    this._follow = true;
    if (this._entries.length === 0) {
      this._index = -1;
      this._selectedId = null;
    } else {
      this._index = this._entries.length - 1;
      this._selectedId = this._entries[this._index].id;
    }
    return this;
  };

  /**
   * Steps the selection by `delta` entries (default +1), staying frozen at the
   * nearest boundary when the step would leave the retained window.
   */
  TimelineState.prototype.step = function (delta) {
    var amount = delta === undefined ? 1 : delta;
    if (!isFiniteNumber(amount) || Math.floor(amount) !== amount) {
      throw new TypeError('TimelineState.step: delta must be a finite integer');
    }
    if (this._entries.length === 0) {
      this._follow = false;
      this._index = -1;
      this._selectedId = null;
      return this;
    }

    var base = this._index < 0 ? 0 : this._index;
    return this.selectIndex(base + amount);
  };

  /**
   * Returns a copy of the leading run of `points` whose timestamps are <= t.
   *
   * @param {Array} points  Poses, index-aligned with `times`.
   * @param {Array<number>} times  Nondecreasing finite timestamps.
   * @param {number} t  Cutoff time (inclusive).
   * @returns {Array} Prefix of `points` with no future poses; inputs untouched.
   */
  function prefixAtTime(points, times, t) {
    if (!Array.isArray(points) || !Array.isArray(times)) {
      throw new TypeError('prefixAtTime: points and times must be arrays');
    }
    if (points.length !== times.length) {
      throw new Error('prefixAtTime: points and times must have matching lengths');
    }
    if (!isFiniteNumber(t)) {
      throw new TypeError('prefixAtTime: t must be a finite number');
    }

    var previousTime = -Infinity;
    for (var i = 0; i < times.length; i++) {
      var time = times[i];
      if (!isFiniteNumber(time)) {
        throw new TypeError('prefixAtTime: times[' + i + '] must be finite');
      }
      if (time < previousTime) {
        throw new Error('prefixAtTime: times must be nondecreasing at index ' + i);
      }
      previousTime = time;
    }

    var limit = t + EPSILON;
    var end = points.length;
    for (var j = 0; j < times.length; j++) {
      if (times[j] > limit) {
        end = j;
        break;
      }
    }
    return points.slice(0, end);
  }

  return {
    TimelineState: TimelineState,
    prefixAtTime: prefixAtTime,
  };
});
