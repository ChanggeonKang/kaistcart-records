export function decodeBase64(text) {
  const raw = atob(text);
  const result = new Uint8Array(raw.length);
  for (let i = 0; i < raw.length; i++) result[i] = raw.charCodeAt(i);
  return result;
}

export function decodeGrid(text, size) {
  const bytes = decodeBase64(text), grid = new Uint8Array(size);
  let offset = 0, i = 0;
  while (i < bytes.length) {
    const value = bytes[i++];
    let length = 0, shift = 0, part;
    do { part = bytes[i++]; length += (part & 127) * 2 ** shift; shift += 7; } while (part & 128);
    grid.fill(value, offset, offset + length);
    offset += length;
  }
  if (offset !== size) throw Error('Invalid baked surface grid');
  return grid;
}
