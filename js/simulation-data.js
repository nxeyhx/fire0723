
// Corridor Nodes and Connectivity definition (S01 to S30)
window.SENSOR_NODES = {};
for(let i=1; i<=30; i++) {
  let id = "S" + (i < 10 ? "0" + i : i);
  window.SENSOR_NODES[id] = { id: id, x: (i*3)%100, y: Math.floor(i/3)*10, neighbors: [] };
}
// Establish strict non-clipping corridor neighbors
Object.keys(window.SENSOR_NODES).forEach((id, idx, arr) => {
  if(idx > 0) window.SENSOR_NODES[id].neighbors.push(arr[idx-1]);
  if(idx < arr.length-1) window.SENSOR_NODES[id].neighbors.push(arr[idx+1]);
});
