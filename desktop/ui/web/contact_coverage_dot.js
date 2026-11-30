import { CSS2DObject } from "nicegui-scene";

export default class CoverageDot {
  create_mesh() {
    this.dot = document.createElement("div");
    this.dot.style.cssText = "width:9px;height:9px;border:1px solid white;border-radius:50%;";
    return new CSS2DObject(this.dot);
  }

  apply_material({ color }) {
    this.dot.style.backgroundColor = color;
  }
}
