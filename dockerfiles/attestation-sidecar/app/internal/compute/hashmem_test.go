package compute

import (
	"bufio"
	"fmt"
	"os"
	"strings"
	"testing"
)

// largestCodeSegment returns the start and size of the largest executable
// mapping of this process: real code, as the sidecar hashes it.
func largestCodeSegment(t testing.TB) (uint64, int) {
	f, err := os.Open("/proc/self/maps")
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	var start, size uint64
	sc := bufio.NewScanner(f)
	for sc.Scan() {
		fields := strings.Fields(sc.Text())
		if len(fields) < 2 || !strings.Contains(fields[1], "x") {
			continue
		}
		var s, e uint64
		fmt.Sscanf(fields[0], "%x-%x", &s, &e)
		if e-s > size {
			start, size = s, e-s
		}
	}
	if size == 0 {
		t.Fatal("no executable mapping")
	}
	return start, int(size)
}

// HashMemory must give the digest of reading the whole range at once.
func TestHashMemoryEqualsReadThenHash(t *testing.T) {
	pid := os.Getpid()
	start, size := largestCodeSegment(t)
	for _, n := range []int{1, 4095, hashChunk - 1, hashChunk, hashChunk + 1, 3*hashChunk + 17, size} {
		if n > size {
			continue
		}
		data, err := ReadMemory(pid, start, n)
		if err != nil {
			t.Fatal(err)
		}
		want := ComputeSHA256(data)
		got, err := HashMemory(pid, start, n)
		if err != nil {
			t.Fatal(err)
		}
		if got != want {
			t.Fatalf("size %d: HashMemory %s, ReadMemory+SHA256 %s", n, got, want)
		}
	}
}

// A range running past the mapping: both hash the bytes they could read.
func TestHashMemoryPastMappingEnd(t *testing.T) {
	pid := os.Getpid()
	start, size := largestCodeSegment(t)
	from := start + uint64(size) - 3*hashChunk
	data, errOld := ReadMemory(pid, from, 3*hashChunk+50*4096)
	got, errNew := HashMemory(pid, from, 3*hashChunk+50*4096)
	if (errOld == nil) != (errNew == nil) {
		t.Fatalf("errors differ: ReadMemory %v, HashMemory %v", errOld, errNew)
	}
	if errOld == nil && got != ComputeSHA256(data) {
		t.Fatalf("digests differ past the mapping end (read %d bytes the old way)", len(data))
	}
}

func BenchmarkReadThenHash(b *testing.B) {
	pid := os.Getpid()
	start, size := largestCodeSegment(b)
	b.ReportAllocs()
	b.SetBytes(int64(size))
	for i := 0; i < b.N; i++ {
		data, _ := ReadMemory(pid, start, size)
		ComputeSHA256(data)
	}
}

func BenchmarkHashMemory(b *testing.B) {
	pid := os.Getpid()
	start, size := largestCodeSegment(b)
	b.ReportAllocs()
	b.SetBytes(int64(size))
	for i := 0; i < b.N; i++ {
		HashMemory(pid, start, size)
	}
}
