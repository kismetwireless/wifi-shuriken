package main

import (
	"fmt"
	"path"
	"sort"
	"strings"
)

// Lister lists one directory on the device.
type Lister interface {
	ListDir(dir string) ([]Entry, error)
}

// Match is a device path a pattern resolved to.
type Match struct {
	Path  string
	Entry Entry
}

func hasMeta(s string) bool {
	return strings.ContainsAny(s, `*?[\`)
}

// matchName matches one path component. FAT names are case-insensitive, so
// literal and wildcard matches ignore case.
func matchName(pattern, name string) (bool, error) {
	if !hasMeta(pattern) {
		return strings.EqualFold(pattern, name), nil
	}
	return path.Match(strings.ToLower(pattern), strings.ToLower(name))
}

// cleanPattern makes a pattern absolute; relative ones start at the SD root.
func cleanPattern(pattern string) string {
	return path.Clean("/" + pattern)
}

// Expand resolves a pattern with *, ? and [...] in any path component. A
// wildcard does not match hidden entries unless hidden is set or the pattern
// component starts with a dot.
func Expand(l Lister, pattern string, hidden bool) ([]Match, error) {
	pattern = cleanPattern(pattern)
	if pattern == "/" {
		return []Match{{Path: "/", Entry: Entry{Name: "/", Dir: true}}}, nil
	}
	if _, err := path.Match(pattern, ""); err != nil {
		return nil, fmt.Errorf("%s: %w", pattern, err)
	}
	parts := strings.Split(strings.TrimPrefix(pattern, "/"), "/")
	listings := map[string][]Entry{}

	dirs := []string{"/"}
	var matches []Match
	for i, part := range parts {
		last := i == len(parts)-1
		var nextDirs []string
		for _, dir := range dirs {
			entries, ok := listings[dir]
			if !ok {
				var err error
				if entries, err = l.ListDir(dir); err != nil {
					// A wildcard may reach directories that vanish or can't be
					// read; only a fully literal walk reports it.
					if !hasMeta(pattern) {
						return nil, err
					}
					continue
				}
				listings[dir] = entries
			}
			for _, e := range entries {
				if hasMeta(part) && e.Hidden && !hidden && !strings.HasPrefix(part, ".") {
					continue
				}
				ok, err := matchName(part, e.Name)
				if err != nil {
					return nil, err
				}
				if !ok {
					continue
				}
				p := path.Join(dir, e.Name)
				if last {
					matches = append(matches, Match{Path: p, Entry: e})
				} else if e.Dir {
					nextDirs = append(nextDirs, p)
				}
			}
		}
		dirs = nextDirs
	}
	if len(matches) == 0 {
		return nil, fmt.Errorf("%s: no such file or directory", pattern)
	}
	sort.Slice(matches, func(a, b int) bool { return matches[a].Path < matches[b].Path })
	return matches, nil
}

// Walk lists every file below dir, depth first, skipping hidden entries
// unless hidden is set.
func Walk(l Lister, dir string, hidden bool, fn func(Match) error) error {
	entries, err := l.ListDir(dir)
	if err != nil {
		return err
	}
	sort.Slice(entries, func(a, b int) bool { return entries[a].Name < entries[b].Name })
	for _, e := range entries {
		if e.Hidden && !hidden {
			continue
		}
		m := Match{Path: path.Join(dir, e.Name), Entry: e}
		if e.Dir {
			if err := Walk(l, m.Path, hidden, fn); err != nil {
				return err
			}
			continue
		}
		if err := fn(m); err != nil {
			return err
		}
	}
	return nil
}
