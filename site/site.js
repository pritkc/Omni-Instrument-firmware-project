// Filter the requirement table on the Evidence page.
const filter = document.getElementById("filter");
if (filter) {
  const rows = document.querySelectorAll("#req tbody tr");
  filter.addEventListener("input", () => {
    const q = filter.value.trim().toLowerCase();
    rows.forEach((row) => { row.hidden = q !== "" && !row.textContent.toLowerCase().includes(q); });
  });
}
