package results

import (
	"runtime/metrics"
	"sync"
	"time"
)

// Memory is one sample of this process's Go heap. The resident memory seen by
// the system (docker stats) also holds garbage not yet collected and freed
// memory the runtime keeps for reuse, so it varies with when the garbage
// collector runs; these values do not.
type Memory struct {
	TMs         int64   `json:"t_ms"`          // wall clock, Unix ms
	HeapLiveMB  float64 `json:"heap_live_mb"`  // live heap after the last garbage collection: the memory in use
	HeapAllocMB float64 `json:"heap_alloc_mb"` // heap objects now, garbage not yet collected included
	GCCycles    uint64  `json:"gc_cycles"`     // garbage collections since the process started
}

const maxMemorySamples = 86400 // one day at one sample per second

var (
	memMu      sync.Mutex
	memSamples []Memory
	memNames   = []string{"/gc/heap/live:bytes", "/memory/classes/heap/objects:bytes", "/gc/cycles/total:gc-cycles"}
)

// SampleMemory records a Memory sample every period until stop is closed.
// Reading runtime metrics does not stop the program (no stop-the-world).
func SampleMemory(period time.Duration, stop <-chan struct{}) {
	s := make([]metrics.Sample, len(memNames))
	for i, n := range memNames {
		s[i].Name = n
	}
	t := time.NewTicker(period)
	defer t.Stop()
	for {
		select {
		case <-stop:
			return
		case now := <-t.C:
			metrics.Read(s)
			m := Memory{TMs: now.UnixMilli(), HeapLiveMB: mb(s[0].Value), HeapAllocMB: mb(s[1].Value),
				GCCycles: s[2].Value.Uint64()}
			memMu.Lock()
			if len(memSamples) < maxMemorySamples {
				memSamples = append(memSamples, m)
			}
			memMu.Unlock()
		}
	}
}

// MemorySnapshot returns the samples recorded since the last Clear.
func MemorySnapshot() []Memory {
	memMu.Lock()
	defer memMu.Unlock()
	return append([]Memory{}, memSamples...)
}

func clearMemory() {
	memMu.Lock()
	memSamples = nil
	memMu.Unlock()
}

// mb is a byte-count metric in MB (10^6 bytes); 0 when the metric is unknown.
func mb(v metrics.Value) float64 {
	if v.Kind() != metrics.KindUint64 {
		return 0
	}
	return float64(v.Uint64()) / 1e6
}
