package main

import (
	"encoding/binary"
	"fmt"
	"reflect"
	"testing"
	"time"
)

type fakeFS map[string][]Entry

func (f fakeFS) ListDir(dir string) ([]Entry, error) {
	e, ok := f[dir]
	if !ok {
		return nil, fmt.Errorf("%s: not found", dir)
	}
	return e, nil
}

var tree = fakeFS{
	"/": {
		{Name: "WiGLE-001.csv"}, {Name: "wigle-002.csv"}, {Name: "scanner.bin"},
		{Name: "logs", Dir: true}, {Name: "old", Dir: true},
		{Name: "System Volume Information", Dir: true, Hidden: true},
		{Name: ".hidden.csv", Hidden: true},
	},
	"/logs":                      {{Name: "a.csv"}, {Name: "b.txt"}, {Name: "deep", Dir: true}},
	"/logs/deep":                 {{Name: "c.csv"}},
	"/old":                       {{Name: "z.csv"}},
	"/System Volume Information": {{Name: "IndexerVolumeGuid"}},
}

func paths(ms []Match) []string {
	var out []string
	for _, m := range ms {
		out = append(out, m.Path)
	}
	return out
}

func TestExpand(t *testing.T) {
	cases := []struct {
		pattern string
		hidden  bool
		want    []string
	}{
		{"*.csv", false, []string{"/WiGLE-001.csv", "/wigle-002.csv"}},
		{"/WIGLE-00?.CSV", false, []string{"/WiGLE-001.csv", "/wigle-002.csv"}},
		{"*.csv", true, []string{"/.hidden.csv", "/WiGLE-001.csv", "/wigle-002.csv"}},
		{".*", false, []string{"/.hidden.csv"}},
		{"*/*.csv", false, []string{"/logs/a.csv", "/old/z.csv"}},
		{"logs/*/c.csv", false, []string{"/logs/deep/c.csv"}},
		{"logs", false, []string{"/logs"}},
		{"/logs/../scanner.bin", false, []string{"/scanner.bin"}},
		{"wigle-00[2-9].csv", false, []string{"/wigle-002.csv"}},
		{"/", false, []string{"/"}},
	}
	for _, c := range cases {
		got, err := Expand(tree, c.pattern, c.hidden)
		if err != nil {
			t.Errorf("Expand(%q): %v", c.pattern, err)
			continue
		}
		if !reflect.DeepEqual(paths(got), c.want) {
			t.Errorf("Expand(%q) = %v, want %v", c.pattern, paths(got), c.want)
		}
	}
	for _, bad := range []string{"nothing*", "missing/file", "scanner.bin/x", "[bad"} {
		if _, err := Expand(tree, bad, false); err == nil {
			t.Errorf("Expand(%q) succeeded, want an error", bad)
		}
	}
}

func TestWalk(t *testing.T) {
	var got []string
	err := Walk(tree, "/logs", false, func(m Match) error {
		got = append(got, m.Path)
		return nil
	})
	if err != nil {
		t.Fatal(err)
	}
	want := []string{"/logs/a.csv", "/logs/b.txt", "/logs/deep/c.csv"}
	if !reflect.DeepEqual(got, want) {
		t.Errorf("Walk = %v, want %v", got, want)
	}
}

func TestSplitRecordResyncs(t *testing.T) {
	rec := encodeRecord(recReply, 7, []byte{cmdHello, 0, 0, 0})
	buf := append([]byte{0x00, 0x53, 0x99}, rec...)
	hdr, body, used, ok := splitRecord(buf[:len(buf)-1])
	if ok || used != 3 {
		t.Fatalf("partial record: ok=%v used=%d, want ok=false used=3", ok, used)
	}
	hdr, body, used, ok = splitRecord(buf)
	if !ok || used != len(buf) || hdr.Type != recReply || hdr.Seq != 7 || len(body) != 4 {
		t.Fatalf("got hdr=%+v body=%v used=%d ok=%v", hdr, body, used, ok)
	}
}

func TestParseDirPage(t *testing.T) {
	p := make([]byte, dirListHdrLen)
	binary.LittleEndian.PutUint32(p[0:], 0x1234)
	binary.LittleEndian.PutUint16(p[4:], 2)
	add := func(name string, size uint64, date, tm uint16, flags uint8) {
		e := make([]byte, dirEntryLen)
		binary.LittleEndian.PutUint64(e[0:], size)
		binary.LittleEndian.PutUint16(e[8:], date)
		binary.LittleEndian.PutUint16(e[10:], tm)
		e[12] = flags
		e[13] = uint8(len(name))
		p = append(append(p, e...), name...)
	}
	// 2026-11-27 14:03:22
	add("a.csv", 5_000_000_000, (2026-1980)<<9|11<<5|27, 14<<11|3<<5|11, 0)
	add("logs", 0, 0, 0, entryDir|entryHidden)

	entries, next, end, err := parseDirPage(p)
	if err != nil {
		t.Fatal(err)
	}
	if next != 0x1234 || end {
		t.Errorf("next=%#x end=%v", next, end)
	}
	want := []Entry{
		{Name: "a.csv", Size: 5_000_000_000, ModTime: time.Date(2026, 11, 27, 14, 3, 22, 0, time.UTC)},
		{Name: "logs", Dir: true, Hidden: true},
	}
	if !reflect.DeepEqual(entries, want) {
		t.Errorf("entries = %+v, want %+v", entries, want)
	}
	if _, _, _, err := parseDirPage(p[:len(p)-1]); err == nil {
		t.Error("truncated page parsed without error")
	}
}

func TestEncodeRecord(t *testing.T) {
	got := encodeRecord(cmdReadFile, 0xbeef, encodeReadFile(1, 0, "/a"))
	want := []byte{0x53, 0x48, 0x0b, 0x01, 26, 0, 0xef, 0xbe,
		1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, '/', 'a'}
	if !reflect.DeepEqual(got, want) {
		t.Errorf("record = % x\nwant     % x", got, want)
	}
}
