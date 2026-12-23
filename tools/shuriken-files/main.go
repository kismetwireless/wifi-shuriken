// shuriken-files lists and copies files on a WiFi Shuriken's SD card over the
// controller's vendor USB interface, without MTP.
//
//	shuriken-files ls [-l] [-h] [-a] [pattern ...]
//	shuriken-files get [-o dir] [-f] [-r] [-a] pattern ...
//	shuriken-files cat pattern ...
//
// Patterns take *, ? and [...] in any path component and match names without
// regard to case. Relative patterns start at the SD root. Quote them so the
// local shell doesn't expand them:
//
//	shuriken-files ls -l '*.csv'
//	shuriken-files get -o logs 'shuriken_*.csv'
//	shuriken-files get -r -o backup /
//
// Connecting resets the capture interface, which stops any capture session in
// progress. Only one program can hold the interface at a time.
package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"io"
	"os"
	"os/signal"
	"path"
	"path/filepath"
	"sort"
	"strings"
	"time"
)

func usage() {
	fmt.Fprintf(os.Stderr, `usage: shuriken-files [-s serial] <command> [options] [pattern ...]

commands:
  ls   [-l] [-h] [-a] [pattern ...]      list files (default /)
  get  [-o dir] [-f] [-r] [-a] pattern ...  copy files to the host
  cat  pattern ...                        write files to stdout

Patterns take *, ? and [...] in any path component, ignore case, and start at
the SD root. Quote them so the shell does not expand them.
`)
}

// parseArgs parses flags anywhere among the positional arguments.
func parseArgs(fs *flag.FlagSet, args []string) ([]string, error) {
	var pos []string
	for {
		if err := fs.Parse(args); err != nil {
			return nil, err
		}
		args = fs.Args()
		if len(args) == 0 {
			return pos, nil
		}
		if args[0] == "--" {
			return append(pos, args[1:]...), nil
		}
		pos = append(pos, args[0])
		args = args[1:]
	}
}

func main() {
	global := flag.NewFlagSet("shuriken-files", flag.ExitOnError)
	global.Usage = usage
	serial := global.String("s", "", "USB serial number of the device to use")
	_ = global.Parse(os.Args[1:])
	if global.NArg() == 0 {
		usage()
		os.Exit(2)
	}
	cmd, args := global.Arg(0), global.Args()[1:]

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt)
	defer stop()

	var run func(context.Context, *Device, []string) error
	switch cmd {
	case "ls":
		run = cmdLs
	case "get":
		run = cmdGet
	case "cat":
		run = cmdCat
	default:
		usage()
		os.Exit(2)
	}

	dev, err := OpenDevice(*serial)
	if err != nil {
		fmt.Fprintln(os.Stderr, "shuriken-files:", err)
		os.Exit(1)
	}
	err = run(ctx, dev, args)
	dev.Close()
	if err != nil {
		if !errors.Is(err, errReported) {
			fmt.Fprintln(os.Stderr, "shuriken-files:", err)
		}
		os.Exit(1)
	}
}

// errReported means the failures were already printed.
var errReported = errors.New("errors reported")

func warn(format string, a ...any) {
	fmt.Fprintf(os.Stderr, "shuriken-files: "+format+"\n", a...)
}

func humanSize(n uint64) string {
	const unit = 1024
	if n < unit {
		return fmt.Sprintf("%d", n)
	}
	v := float64(n)
	for _, suffix := range []string{"K", "M", "G", "T"} {
		v /= unit
		if v < unit {
			return fmt.Sprintf("%.1f%s", v, suffix)
		}
	}
	return fmt.Sprintf("%.1fP", v/unit)
}

func cmdLs(_ context.Context, dev *Device, args []string) error {
	fs := flag.NewFlagSet("ls", flag.ExitOnError)
	long := fs.Bool("l", false, "long listing: size, modification time (UTC), name")
	human := fs.Bool("h", false, "human-readable sizes with -l")
	all := fs.Bool("a", false, "include hidden files")
	patterns, err := parseArgs(fs, args)
	if err != nil {
		return err
	}
	if len(patterns) == 0 {
		patterns = []string{"/"}
	}

	show := func(name string, e Entry) {
		if e.Dir {
			name += "/"
		}
		if !*long {
			fmt.Println(name)
			return
		}
		size := fmt.Sprintf("%d", e.Size)
		if *human {
			size = humanSize(e.Size)
		}
		when := "                "
		if !e.ModTime.IsZero() {
			when = e.ModTime.Format("2006-01-02 15:04")
		}
		fmt.Printf("%12s  %s  %s\n", size, when, name)
	}

	failed := false
	var files []Match
	var dirs []Match
	for _, p := range patterns {
		matches, err := Expand(dev, p, *all)
		if err != nil {
			warn("%v", err)
			failed = true
			continue
		}
		for _, m := range matches {
			if m.Entry.Dir {
				dirs = append(dirs, m)
			} else {
				files = append(files, m)
			}
		}
	}
	for _, m := range files {
		show(m.Path, m.Entry)
	}
	for i, d := range dirs {
		entries, err := dev.ListDir(d.Path)
		if err != nil {
			warn("%v", err)
			failed = true
			continue
		}
		if len(dirs) > 1 || len(files) > 0 {
			if i > 0 || len(files) > 0 {
				fmt.Println()
			}
			fmt.Printf("%s:\n", d.Path)
		}
		sort.Slice(entries, func(a, b int) bool { return entries[a].Name < entries[b].Name })
		for _, e := range entries {
			if e.Hidden && !*all {
				continue
			}
			show(e.Name, e)
		}
	}
	if failed {
		return errReported
	}
	return nil
}

// progressBar reports a copy's progress on stderr when it is a terminal.
type progressBar struct {
	name  string
	start time.Time
	last  time.Time
	tty   bool
}

func newProgress(name string) *progressBar {
	st, err := os.Stderr.Stat()
	return &progressBar{
		name:  name,
		start: time.Now(),
		tty:   err == nil && st.Mode()&os.ModeCharDevice != 0,
	}
}

func (p *progressBar) update(done, total uint64) {
	if !p.tty {
		return
	}
	now := time.Now()
	if now.Sub(p.last) < 200*time.Millisecond && done != total {
		return
	}
	p.last = now
	rate := float64(done) / now.Sub(p.start).Seconds()
	fmt.Fprintf(os.Stderr, "\r\033[K%s  %s / %s  %s/s", p.name, humanSize(done),
		humanSize(total), humanSize(uint64(rate)))
}

func (p *progressBar) finish(done uint64) {
	elapsed := time.Since(p.start)
	if p.tty {
		fmt.Fprint(os.Stderr, "\r\033[K")
	}
	rate := float64(done) / elapsed.Seconds()
	fmt.Fprintf(os.Stderr, "%s  %s in %.1fs  %s/s\n", p.name, humanSize(done),
		elapsed.Seconds(), humanSize(uint64(rate)))
}

type countingWriter struct {
	w io.Writer
	n uint64
}

func (c *countingWriter) Write(b []byte) (int, error) {
	n, err := c.w.Write(b)
	c.n += uint64(n)
	return n, err
}

// copyFile copies one device file to dest through a temporary file, so an
// interrupted copy never leaves a short file under the real name.
func copyFile(ctx context.Context, dev *Device, m Match, dest string, force bool) error {
	if _, err := os.Lstat(dest); err == nil && !force {
		return fmt.Errorf("%s: already exists (use -f to overwrite)", dest)
	}
	if err := os.MkdirAll(filepath.Dir(dest), 0o755); err != nil {
		return err
	}
	tmp, err := os.CreateTemp(filepath.Dir(dest), "."+filepath.Base(dest)+".part-*")
	if err != nil {
		return err
	}
	defer os.Remove(tmp.Name())

	bar := newProgress(m.Path)
	cw := &countingWriter{w: tmp}
	info, err := dev.ReadFile(ctx, m.Path, 0, cw, bar.update)
	if err != nil {
		if bar.tty {
			fmt.Fprint(os.Stderr, "\r\033[K")
		}
		tmp.Close()
		return err
	}
	if err := tmp.Close(); err != nil {
		return err
	}
	if err := os.Chmod(tmp.Name(), 0o644); err != nil {
		return err
	}
	if !info.ModTime.IsZero() {
		_ = os.Chtimes(tmp.Name(), info.ModTime, info.ModTime)
	}
	if err := os.Rename(tmp.Name(), dest); err != nil {
		return err
	}
	bar.finish(cw.n)
	return nil
}

func cmdGet(ctx context.Context, dev *Device, args []string) error {
	fs := flag.NewFlagSet("get", flag.ExitOnError)
	outDir := fs.String("o", ".", "directory to copy into")
	force := fs.Bool("f", false, "overwrite existing local files")
	recurse := fs.Bool("r", false, "copy directories and everything below them")
	all := fs.Bool("a", false, "include hidden files")
	patterns, err := parseArgs(fs, args)
	if err != nil {
		return err
	}
	if len(patterns) == 0 {
		return errors.New("get: no files given")
	}

	failed := false
	copyOne := func(m Match, rel string) error {
		if ctx.Err() != nil {
			return ctx.Err()
		}
		dest := filepath.Join(*outDir, filepath.FromSlash(rel))
		if err := copyFile(ctx, dev, m, dest, *force); err != nil {
			if ctx.Err() != nil {
				return ctx.Err()
			}
			warn("%v", err)
			failed = true
		}
		return nil
	}

	for _, p := range patterns {
		matches, err := Expand(dev, p, *all)
		if err != nil {
			warn("%v", err)
			failed = true
			continue
		}
		for _, m := range matches {
			if !m.Entry.Dir {
				if err := copyOne(m, m.Entry.Name); err != nil {
					return err
				}
				continue
			}
			if !*recurse {
				warn("%s: is a directory (use -r)", m.Path)
				failed = true
				continue
			}
			// The directory itself lands in the output directory, so "/"
			// copies the card's contents and "/logs" makes ./logs.
			base := path.Dir(m.Path)
			err := Walk(dev, m.Path, *all, func(f Match) error {
				return copyOne(f, strings.TrimPrefix(f.Path, strings.TrimSuffix(base, "/")+"/"))
			})
			if err != nil {
				if ctx.Err() != nil {
					return err
				}
				warn("%v", err)
				failed = true
			}
		}
	}
	if failed {
		return errReported
	}
	return nil
}

func cmdCat(ctx context.Context, dev *Device, args []string) error {
	fs := flag.NewFlagSet("cat", flag.ExitOnError)
	patterns, err := parseArgs(fs, args)
	if err != nil {
		return err
	}
	if len(patterns) == 0 {
		return errors.New("cat: no files given")
	}
	for _, p := range patterns {
		matches, err := Expand(dev, p, false)
		if err != nil {
			return err
		}
		for _, m := range matches {
			if m.Entry.Dir {
				return fmt.Errorf("%s: is a directory", m.Path)
			}
			if _, err := dev.ReadFile(ctx, m.Path, 0, os.Stdout, nil); err != nil {
				return err
			}
		}
	}
	return nil
}
