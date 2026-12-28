// The pack is an optional transfer optimization. The XML's original meshes
// remain directly usable on hosts and browsers without stream decompression.
async function fetchBytes(path, version) {
  const url = new URL(path, import.meta.url);
  url.searchParams.set("v", version);
  const response = await fetch(url);
  if (!response.ok) throw new Error(`Cannot load ${path} (HTTP ${response.status})`);
  return new Uint8Array(await response.arrayBuffer());
}

async function unpack(paths, version) {
  let bytes = await fetchBytes("assets/meshes.bin", version);
  // Some hosts send Content-Encoding: gzip and the browser already decoded it.
  if (bytes[0] === 0x1f && bytes[1] === 0x8b) {
    const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
    bytes = new Uint8Array(await new Response(stream).arrayBuffer());
  }
  const end = bytes.subarray(0, 8192).indexOf(10);
  if (end < 0) throw new Error("Missing mesh index");
  const header = JSON.parse(new TextDecoder().decode(bytes.subarray(0, end)));
  if (header.version !== version) throw new Error("Mesh version mismatch");

  let offset = end + 1;
  const result = new Map();
  for (const [name, size] of header.meshes) {
    if (!Number.isSafeInteger(size) || size <= 0 || offset + size > bytes.length || result.has(name)) {
      throw new Error("Invalid mesh index");
    }
    // Each mesh owns its ArrayBuffer so STLLoader.parse(mesh.buffer) works.
    if (paths.includes(name)) result.set(name, bytes.slice(offset, offset + size));
    offset += size;
  }
  if (offset !== bytes.length || paths.some(name => !result.has(name))) {
    throw new Error("Incomplete mesh pack");
  }
  return result;
}

export async function loadMeshes(paths, version) {
  if (typeof DecompressionStream === "function") {
    try {
      return await unpack(paths, String(version));
    } catch (error) {
      console.warn("Loading individual STL files instead of the mesh pack.", error);
    }
  }
  return new Map(await Promise.all(paths.map(async name =>
    [name, await fetchBytes(`sim/${name}`, version)]
  )));
}
