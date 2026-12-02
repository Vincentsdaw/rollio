import { afterEach, expect, it, vi } from "vitest";
import { PreviewDecoderRegistry } from "./preview-decoder";

class TestDecoder {
  static instances: TestDecoder[] = [];
  state = 'configured';
  decodeQueueSize = 0;
  decode = vi.fn(() => { this.decodeQueueSize++; });
  configure = vi.fn();
  close = vi.fn(() => { this.state = 'closed'; });
  constructor() { TestDecoder.instances.push(this); }
}
afterEach(()=>{ vi.unstubAllGlobals(); TestDecoder.instances=[]; });
it('observer decoding has a fixed queue budget and recovers on reconfiguration',()=>{
  vi.stubGlobal('VideoDecoder',TestDecoder);
  vi.stubGlobal('EncodedVideoChunk',class {});
  const registry=new PreviewDecoderRegistry(4);
  const overloaded=vi.fn();
  registry.configure('left',0,new Uint8Array(),320,240,vi.fn(),overloaded);
  for(let frame=0;frame<200;frame++) registry.decode('left',new Uint8Array([1]),frame,frame,true);
  expect(TestDecoder.instances[0].decode).toHaveBeenCalledTimes(4);
  expect(TestDecoder.instances[0].close).toHaveBeenCalledTimes(1);
  expect(overloaded).toHaveBeenCalledTimes(1);
  registry.configure('left',0,new Uint8Array(),320,240,vi.fn(),overloaded);
  registry.decode('left',new Uint8Array([1]),300,300,true);
  expect(TestDecoder.instances[1].decode).toHaveBeenCalledTimes(1);
  registry.closeAll();
});
it('existing UI callers retain their original queue policy',()=>{
  vi.stubGlobal('VideoDecoder',TestDecoder);
  vi.stubGlobal('EncodedVideoChunk',class {});
  const registry=new PreviewDecoderRegistry();
  registry.configure('left',0,new Uint8Array(),320,240,vi.fn());
  for(let frame=0;frame<8;frame++) registry.decode('left',new Uint8Array([1]),frame,frame,true);
  expect(TestDecoder.instances[0].decode).toHaveBeenCalledTimes(8);
  registry.closeAll();
});
