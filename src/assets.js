export async function read(path) {
  const response = await fetch(new URL("../" + path, import.meta.url));
  if (!response.ok) throw new Error(path + " returned " + response.status);
  return new Uint8Array(await response.arrayBuffer());
}
export async function unpack(bytes) {
  const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
  return new Uint8Array(await new Response(stream).arrayBuffer());
}
