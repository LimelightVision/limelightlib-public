// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

package com.limelightvision;

/** A per-class object counter result from the neural counter pipeline. */
public class CounterTarget {
  /** Creates an empty CounterTarget. */
  public CounterTarget() {}

  /** Class index from the class list. */
  public int classId = -1;

  /** Human-readable class name. */
  public String className = "";

  /** Count of detected objects in this class. */
  public int count;
}
