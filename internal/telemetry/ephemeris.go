// Package telemetry implements AetherLab's low-bandwidth ephemeris codec.
//
// It mirrors src/lib/telemetry/ephemerisCodec.ts byte for byte: quantized
// samples, second-order polynomial prediction residuals, ZigZag, and an
// Elias-Fano style split into l verbatim low bits plus unary high parts.
// Each block stores its two preceding samples so random access decodes a
// single block.
package telemetry

import (
	"encoding/binary"
	"errors"
	"fmt"
	"math"
)

var magic = [4]byte{'A', 'E', 'P', '1'}

const (
	version         = 1
	defaultBlockLen = 64
)

// Options controls quantization scales and block size.
type Options struct {
	Scales    []float64
	BlockSize int
}

type byteWriter struct{ buf []byte }

func (w *byteWriter) u8(v byte)   { w.buf = append(w.buf, v) }
func (w *byteWriter) u16(v uint16) { w.buf = binary.LittleEndian.AppendUint16(w.buf, v) }
func (w *byteWriter) u32(v uint32) { w.buf = binary.LittleEndian.AppendUint32(w.buf, v) }
func (w *byteWriter) f64(v float64) {
	w.buf = binary.LittleEndian.AppendUint64(w.buf, math.Float64bits(v))
}
func (w *byteWriter) varint(v uint32) { w.buf = binary.AppendUvarint(w.buf, uint64(v)) }
func (w *byteWriter) raw(data []byte) { w.buf = append(w.buf, data...) }

type byteReader struct {
	data []byte
	off  int
}

func (r *byteReader) remaining() int { return len(r.data) - r.off }

func (r *byteReader) u8() (byte, error) {
	if r.off >= len(r.data) {
		return 0, errors.New("ephemeris: truncated")
	}
	v := r.data[r.off]
	r.off++
	return v, nil
}

func (r *byteReader) u16() (uint16, error) {
	if r.remaining() < 2 {
		return 0, errors.New("ephemeris: truncated")
	}
	v := binary.LittleEndian.Uint16(r.data[r.off:])
	r.off += 2
	return v, nil
}

func (r *byteReader) u32() (uint32, error) {
	if r.remaining() < 4 {
		return 0, errors.New("ephemeris: truncated")
	}
	v := binary.LittleEndian.Uint32(r.data[r.off:])
	r.off += 4
	return v, nil
}

func (r *byteReader) f64() (float64, error) {
	if r.remaining() < 8 {
		return 0, errors.New("ephemeris: truncated")
	}
	v := math.Float64frombits(binary.LittleEndian.Uint64(r.data[r.off:]))
	r.off += 8
	return v, nil
}

func (r *byteReader) varint() (uint32, error) {
	value, read := binary.Uvarint(r.data[r.off:])
	if read <= 0 {
		return 0, errors.New("ephemeris: bad varint")
	}
	r.off += read
	return uint32(value), nil
}

func (r *byteReader) raw(n int) ([]byte, error) {
	if n < 0 || r.remaining() < n {
		return nil, errors.New("ephemeris: truncated")
	}
	out := r.data[r.off : r.off+n]
	r.off += n
	return out, nil
}

type bitWriter struct {
	buf     []byte
	current byte
	bits    uint
}

func (w *bitWriter) bit(v uint64) {
	w.current |= byte(v&1) << w.bits
	w.bits++
	if w.bits == 8 {
		w.buf = append(w.buf, w.current)
		w.current = 0
		w.bits = 0
	}
}

func (w *bitWriter) write(v uint64, count int) {
	for i := 0; i < count; i++ {
		w.bit(v)
		v >>= 1
	}
}

func (w *bitWriter) unary(v uint64) {
	for i := uint64(0); i < v; i++ {
		w.bit(0)
	}
	w.bit(1)
}

func (w *bitWriter) finish() []byte {
	if w.bits > 0 {
		w.buf = append(w.buf, w.current)
		w.current = 0
		w.bits = 0
	}
	return w.buf
}

type bitReader struct {
	data []byte
	pos  int
}

func (r *bitReader) bit() (uint64, error) {
	index := r.pos >> 3
	if index >= len(r.data) {
		return 0, errors.New("ephemeris: truncated bitstream")
	}
	v := (r.data[index] >> uint(r.pos&7)) & 1
	r.pos++
	return uint64(v), nil
}

func (r *bitReader) read(count int) (uint64, error) {
	var v uint64
	for i := 0; i < count; i++ {
		b, err := r.bit()
		if err != nil {
			return 0, err
		}
		v |= b << uint(i)
	}
	return v, nil
}

func (r *bitReader) unary() (uint64, error) {
	var count uint64
	for {
		b, err := r.bit()
		if err != nil {
			return 0, err
		}
		if b == 1 {
			return count, nil
		}
		count++
	}
}

func zigzagEncode(v int64) uint64 { return uint64(v<<1) ^ uint64(v>>63) }
func zigzagDecode(v uint64) int64 { return int64(v>>1) ^ -int64(v&1) }

func bestLowBits(values []uint64) int {
	var max uint64
	for _, v := range values {
		if v > max {
			max = v
		}
	}
	upper := 30
	if max > 0 {
		if candidate := int(math.Ceil(math.Log2(float64(max + 1)))); candidate < upper {
			upper = candidate
		}
	}
	best, bestBits := 0, math.MaxInt64
	for l := 0; l <= upper; l++ {
		bits := len(values) * l
		for _, v := range values {
			bits += int(v>>uint(l)) + 1
			if bits >= bestBits {
				break
			}
		}
		if bits < bestBits {
			bestBits = bits
			best = l
		}
	}
	return best
}

// Encode compresses a multi-channel ephemeris.
func Encode(samples [][]float64, opts Options) ([]byte, error) {
	if len(samples) < 2 {
		return nil, errors.New("ephemeris: at least two samples are required")
	}
	channels := len(samples[0])
	if channels < 1 || channels > 64 {
		return nil, errors.New("ephemeris: channels must be in [1, 64]")
	}
	for _, sample := range samples {
		if len(sample) != channels {
			return nil, errors.New("ephemeris: channel count mismatch")
		}
		for _, v := range sample {
			if math.IsNaN(v) || math.IsInf(v, 0) {
				return nil, errors.New("ephemeris: non-finite sample")
			}
		}
	}
	scales := opts.Scales
	if scales == nil {
		scales = make([]float64, channels)
		for c := 0; c < channels; c++ {
			max := 1e-12
			for _, sample := range samples {
				if a := math.Abs(sample[c]); a > max {
					max = a
				}
			}
			scales[c] = max / (1 << 20)
		}
	}
	if len(scales) != channels {
		return nil, errors.New("ephemeris: scale count mismatch")
	}
	for _, scale := range scales {
		if !(scale > 0) || math.IsInf(scale, 0) || math.IsNaN(scale) {
			return nil, errors.New("ephemeris: invalid scale")
		}
	}
	blockSize := opts.BlockSize
	if blockSize == 0 {
		blockSize = defaultBlockLen
	}
	if blockSize < 8 || blockSize > 1024 {
		return nil, errors.New("ephemeris: block size must be in [8, 1024]")
	}
	count := len(samples)
	quantized := make([][]int64, count)
	for k, sample := range samples {
		quantized[k] = make([]int64, channels)
		for c, v := range sample {
			q := int64(math.Round(v / scales[c]))
			if q >= 1<<30 || q <= -(1<<30) {
				return nil, errors.New("ephemeris: quantized value out of range")
			}
			quantized[k][c] = q
		}
	}

	w := &byteWriter{}
	w.raw(magic[:])
	w.u8(version)
	w.u16(uint16(channels))
	w.u32(uint32(count))
	w.u16(uint16(blockSize))
	for _, scale := range scales {
		w.f64(scale)
	}
	for sample := 0; sample < 2; sample++ {
		for c := 0; c < channels; c++ {
			w.varint(uint32(zigzagEncode(quantized[sample][c])))
		}
	}
	blockCount := 0
	if count > 2 {
		blockCount = (count - 2 + blockSize - 1) / blockSize
	}
	w.u32(uint32(blockCount))
	tableOffset := len(w.buf)
	for b := 0; b < blockCount; b++ {
		w.u32(0)
	}
	offsets := make([]uint32, blockCount)
	for b := 0; b < blockCount; b++ {
		offsets[b] = uint32(len(w.buf))
		start := 2 + b*blockSize
		end := start + blockSize
		if end > count {
			end = count
		}
		for c := 0; c < channels; c++ {
			prev2 := quantized[start-2][c]
			prev1 := quantized[start-1][c]
			w.varint(uint32(zigzagEncode(prev2)))
			w.varint(uint32(zigzagEncode(prev1)))
			residuals := make([]uint64, 0, end-start)
			a, bb := prev2, prev1
			for k := start; k < end; k++ {
				q := quantized[k][c]
				residuals = append(residuals, zigzagEncode(q-(2*bb-a)))
				a, bb = bb, q
			}
			lowBits := bestLowBits(residuals)
			low := &bitWriter{}
			high := &bitWriter{}
			for _, v := range residuals {
				low.write(v&((1<<uint(lowBits))-1), lowBits)
				high.unary(v >> uint(lowBits))
			}
			lowBytes := low.finish()
			highBytes := high.finish()
			w.u8(byte(lowBits))
			w.varint(uint32(len(lowBytes)))
			w.varint(uint32(len(highBytes)))
			w.raw(lowBytes)
			w.raw(highBytes)
		}
	}
	for b, offset := range offsets {
		binary.LittleEndian.PutUint32(w.buf[tableOffset+b*4:], offset)
	}
	return w.buf, nil
}

type header struct {
	channels      int
	count         int
	blockSize     int
	scales        []float64
	seeds         [][]int64
	blockCount    int
	tableOffset   int
	blockDataFrom int
}

func readHeader(buf []byte) (*header, error) {
	r := &byteReader{data: buf}
	for _, expected := range magic {
		b, err := r.u8()
		if err != nil || b != expected {
			return nil, errors.New("ephemeris: bad magic")
		}
	}
	v, err := r.u8()
	if err != nil || v != version {
		return nil, fmt.Errorf("ephemeris: unsupported version %d", v)
	}
	channels16, err := r.u16()
	if err != nil {
		return nil, err
	}
	count32, err := r.u32()
	if err != nil {
		return nil, err
	}
	blockSize16, err := r.u16()
	if err != nil {
		return nil, err
	}
	channels, count, blockSize := int(channels16), int(count32), int(blockSize16)
	if channels < 1 || channels > 64 || count < 2 || blockSize < 8 {
		return nil, errors.New("ephemeris: corrupt header")
	}
	scales := make([]float64, channels)
	for c := range scales {
		scale, err := r.f64()
		if err != nil {
			return nil, err
		}
		scales[c] = scale
	}
	seeds := make([][]int64, 2)
	for s := 0; s < 2; s++ {
		seeds[s] = make([]int64, channels)
		for c := 0; c < channels; c++ {
			raw, err := r.varint()
			if err != nil {
				return nil, err
			}
			seeds[s][c] = zigzagDecode(uint64(raw))
		}
	}
	blockCount32, err := r.u32()
	if err != nil {
		return nil, err
	}
	tableOffset := r.off
	blockCount := int(blockCount32)
	if tableOffset+blockCount*4 > len(buf) {
		return nil, errors.New("ephemeris: truncated block table")
	}
	r.off += blockCount * 4
	return &header{
		channels:      channels,
		count:         count,
		blockSize:     blockSize,
		scales:        scales,
		seeds:         seeds,
		blockCount:    blockCount,
		tableOffset:   tableOffset,
		blockDataFrom: r.off,
	}, nil
}

func decodeBlock(h *header, buf []byte, block int) ([][]int64, error) {
	offset := int(binary.LittleEndian.Uint32(buf[h.tableOffset+block*4:]))
	if offset == 0 {
		offset = h.blockDataFrom
	}
	r := &byteReader{data: buf, off: offset}
	start := 2 + block*h.blockSize
	end := start + h.blockSize
	if end > h.count {
		end = h.count
	}
	out := make([][]int64, end-start)
	for k := range out {
		out[k] = make([]int64, h.channels)
	}
	for c := 0; c < h.channels; c++ {
		raw2, err := r.varint()
		if err != nil {
			return nil, err
		}
		raw1, err := r.varint()
		if err != nil {
			return nil, err
		}
		prev2, prev1 := zigzagDecode(uint64(raw2)), zigzagDecode(uint64(raw1))
		lowBits, err := r.u8()
		if err != nil {
			return nil, err
		}
		lowLen, err := r.varint()
		if err != nil {
			return nil, err
		}
		highLen, err := r.varint()
		if err != nil {
			return nil, err
		}
		lowRaw, err := r.raw(int(lowLen))
		if err != nil {
			return nil, err
		}
		highRaw, err := r.raw(int(highLen))
		if err != nil {
			return nil, err
		}
		low := &bitReader{data: lowRaw}
		high := &bitReader{data: highRaw}
		for k := 0; k < end-start; k++ {
			highPart, err := high.unary()
			if err != nil {
				return nil, err
			}
			lowPart, err := low.read(int(lowBits))
			if err != nil {
				return nil, err
			}
			value := highPart<<uint(lowBits) | lowPart
			q := 2*prev1 - prev2 + zigzagDecode(value)
			out[k][c] = q
			prev2, prev1 = prev1, q
		}
	}
	return out, nil
}

// DecodeAll expands every sample.
func DecodeAll(buf []byte) ([][]float64, error) {
	h, err := readHeader(buf)
	if err != nil {
		return nil, err
	}
	out := make([][]float64, 0, h.count)
	for s := 0; s < 2; s++ {
		sample := make([]float64, h.channels)
		for c := 0; c < h.channels; c++ {
			sample[c] = float64(h.seeds[s][c]) * h.scales[c]
		}
		out = append(out, sample)
	}
	for b := 0; b < h.blockCount; b++ {
		block, err := decodeBlock(h, buf, b)
		if err != nil {
			return nil, err
		}
		for _, q := range block {
			sample := make([]float64, h.channels)
			for c := 0; c < h.channels; c++ {
				sample[c] = float64(q[c]) * h.scales[c]
			}
			out = append(out, sample)
		}
	}
	return out, nil
}

// DecodeAt returns one sample by decoding only its block.
func DecodeAt(buf []byte, index int) ([]float64, error) {
	h, err := readHeader(buf)
	if err != nil {
		return nil, err
	}
	if index < 0 || index >= h.count {
		return nil, errors.New("ephemeris: index out of range")
	}
	if index < 2 {
		sample := make([]float64, h.channels)
		for c := 0; c < h.channels; c++ {
			sample[c] = float64(h.seeds[index][c]) * h.scales[c]
		}
		return sample, nil
	}
	block := (index - 2) / h.blockSize
	within := (index - 2) % h.blockSize
	decoded, err := decodeBlock(h, buf, block)
	if err != nil {
		return nil, err
	}
	sample := make([]float64, h.channels)
	for c := 0; c < h.channels; c++ {
		sample[c] = float64(decoded[within][c]) * h.scales[c]
	}
	return sample, nil
}

// DecodeRange expands a half-open index range.
func DecodeRange(buf []byte, start, end int) ([][]float64, error) {
	h, err := readHeader(buf)
	if err != nil {
		return nil, err
	}
	if start < 0 || end > h.count || start > end {
		return nil, errors.New("ephemeris: range out of bounds")
	}
	out := make([][]float64, 0, end-start)
	for index := start; index < end && index < 2; index++ {
		sample := make([]float64, h.channels)
		for c := 0; c < h.channels; c++ {
			sample[c] = float64(h.seeds[index][c]) * h.scales[c]
		}
		out = append(out, sample)
	}
	firstBlock := 0
	if start >= 2 {
		firstBlock = (start - 2) / h.blockSize
	}
	lastBlock := -1
	if end > 2 {
		lastBlock = (end - 3) / h.blockSize
	}
	for b := firstBlock; b <= lastBlock; b++ {
		block, err := decodeBlock(h, buf, b)
		if err != nil {
			return nil, err
		}
		blockStart := 2 + b*h.blockSize
		for k, q := range block {
			index := blockStart + k
			if index < start || index >= end {
				continue
			}
			sample := make([]float64, h.channels)
			for c := 0; c < h.channels; c++ {
				sample[c] = float64(q[c]) * h.scales[c]
			}
			out = append(out, sample)
		}
	}
	return out, nil
}

// Compression returns the wire reduction (0.8 means 80% smaller).
func Compression(samples [][]float64, buf []byte) float64 {
	if len(samples) == 0 || len(samples[0]) == 0 {
		return 0
	}
	raw := len(samples) * len(samples[0]) * 8
	if raw == 0 {
		return 0
	}
	return 1 - float64(len(buf))/float64(raw)
}

// Count returns the number of samples stored in a buffer.
func Count(buf []byte) (int, error) {
	h, err := readHeader(buf)
	if err != nil {
		return 0, err
	}
	return h.count, nil
}

// Scales returns the per-channel quantization scales.
func Scales(buf []byte) ([]float64, error) {
	h, err := readHeader(buf)
	if err != nil {
		return nil, err
	}
	return h.scales, nil
}
