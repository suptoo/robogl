import type { Span } from './diagnostics';
import type { Dim } from './units';

export type Expr =
  | { k: 'num'; value: number; dim: Dim; unit?: string; span: Span }
  | { k: 'str'; value: string; span: Span }
  | { k: 'bool'; value: boolean; span: Span }
  | { k: 'name'; name: string; span: Span }
  | { k: 'field'; obj: Expr; name: string; nameSpan: Span; span: Span }
  | { k: 'call'; fn: Expr; args: Expr[]; named: { name: string; value: Expr }[]; span: Span }
  | { k: 'vec'; items: Expr[]; span: Span }
  | { k: 'range'; lo: Expr; hi: Expr; span: Span }
  | { k: 'un'; op: '-' | 'not'; e: Expr; span: Span }
  | { k: 'bin'; op: string; a: Expr; b: Expr; span: Span };

export interface Prop { name: string; path: string[]; value: Expr; span: Span; nameSpan: Span }

export interface ElementNode {
  k: 'element';
  type: string; typeSpan: Span;
  name?: string; nameSpan?: Span;
  on?: string; onSpan?: Span;
  props: Prop[];
  children: ElementNode[];
  doc?: string;
  span: Span;
  /** Offset just after "{", where a new line can be inserted; undefined when there is no block. */
  bodyStart?: number;
  bodyEnd?: number;
}

export interface PartDecl { k: 'part'; name: string; base: string; baseSpan: Span; props: Prop[]; doc?: string; span: Span; nameSpan: Span }
export interface Swap { name: string; nameSpan: Span; type: string; typeSpan: Span; props: Prop[]; span: Span }
export interface RobotDecl {
  k: 'robot'; name: string; nameSpan: Span; base?: string; baseSpan?: Span;
  props: Prop[]; children: ElementNode[]; removes: { name: string; span: Span }[]; swaps: Swap[];
  doc?: string; span: Span; bodyStart: number; bodyEnd: number;
}
export interface SceneDecl { k: 'scene'; name: string; nameSpan: Span; props: Prop[]; children: ElementNode[]; doc?: string; span: Span; bodyStart: number; bodyEnd: number }
export interface FnDecl { k: 'fn'; name: string; nameSpan: Span; params: { name: string; span: Span }[]; body: Expr; doc?: string; span: Span }
export interface LetDecl { k: 'let'; name: string; nameSpan: Span; value: Expr; doc?: string; span: Span }
export interface Param { name: string; span: Span; type?: string; def?: Expr }
export interface BehaviorDecl { k: 'behavior'; name: string; nameSpan: Span; params: Param[]; scene?: string; sceneSpan?: Span; body: Stmt[]; doc?: string; span: Span }

export type Stmt =
  | { k: 'let'; name: string; value: Expr; span: Span; nameSpan: Span }
  | { k: 'assign'; target: Expr; value: Expr; span: Span }
  | { k: 'move'; target: Expr; to: Expr; over?: Expr; speed?: Expr; facing?: Expr; span: Span }
  | { k: 'turn'; target: Expr; to?: Expr; by?: Expr; over?: Expr; speed?: Expr; span: Span }
  | { k: 'drive'; target: Expr; dir?: 'forward' | 'back'; dist?: Expr; to?: Expr; speed?: Expr; span: Span }
  | { k: 'steer'; target: Expr; speed: Expr; turning?: Expr; span: Span }
  | { k: 'open' | 'close' | 'stop'; target?: Expr; span: Span }
  | { k: 'wait'; time?: Expr; until?: Expr; upTo?: Expr; span: Span }
  | { k: 'if'; cond: Expr; then: Stmt[]; else?: Stmt[]; span: Span }
  | { k: 'while'; cond: Expr; body: Stmt[]; span: Span }
  | { k: 'repeat'; times?: Expr; body: Stmt[]; span: Span }
  | { k: 'every'; period: Expr; body: Stmt[]; span: Span }
  | { k: 'for'; name: string; nameSpan: Span; range: Expr; body: Stmt[]; span: Span }
  | { k: 'together'; branches: Stmt[]; span: Span }
  | { k: 'do'; name: string; nameSpan: Span; args: Expr[]; named: { name: string; value: Expr }[]; span: Span }
  | { k: 'say'; parts: Expr[]; span: Span }
  | { k: 'fail'; message?: Expr; span: Span }
  | { k: 'break' | 'return'; span: Span };

export interface Claim {
  op: 'always' | 'never' | 'eventually' | 'finally' | 'finishes';
  cond?: Expr;
  /** eventually C by T / finishes by T */
  by?: Expr;
  /** window: after T, or from A to B */
  from?: Expr;
  to?: Expr;
  /** eventually C for T: must hold without a gap for T */
  hold?: Expr;
  text: string;
  span: Span;
}
export interface VerifyDecl {
  k: 'verify'; title: string; titleSpan: Span; scene?: string; sceneSpan?: Span;
  run?: { name: string; nameSpan: Span; args: Expr[]; named: { name: string; value: Expr }[] };
  limit?: Expr; claims: Claim[]; doc?: string; span: Span;
}
export interface Vary { path: string[]; range?: Expr; by?: Expr; span: Span; text: string }
export interface StressDecl { k: 'stress'; title: string; titleSpan: Span; of?: string; ofSpan?: Span; runs?: Expr; seed?: Expr; require?: Expr; vary: Vary[]; doc?: string; span: Span }

export type PanelItem =
  | { k: 'title'; label: string; span: Span }
  | { k: 'button'; label: string; run: string; runSpan: Span; args: Expr[]; named: { name: string; value: Expr }[]; span: Span }
  | { k: 'slider'; label: string; target: Expr; range?: Expr; span: Span }
  | { k: 'gauge' | 'chart' | 'lamp' | 'number'; label: string; shows: Expr[]; range?: Expr; span: Span }
  | { k: 'joystick'; label: string; target: Expr; span: Span };
export interface PanelDecl { k: 'panel'; scene?: string; sceneSpan?: Span; items: PanelItem[]; doc?: string; span: Span }
export interface UseDecl { k: 'use'; path: string; span: Span }

export type Decl = PartDecl | RobotDecl | SceneDecl | FnDecl | LetDecl | BehaviorDecl | VerifyDecl | StressDecl | PanelDecl | UseDecl;
export interface Program { decls: Decl[]; file?: string; source: string }
