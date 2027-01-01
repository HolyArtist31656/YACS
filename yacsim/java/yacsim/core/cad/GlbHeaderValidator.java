// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.cad;

import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Objects;

/**
 * Lightweight structural check of a binary glTF 2.0 ({@code .glb}) asset, meant to run before the
 * asset is loaded.
 *
 * <p>It checks the size limit, the 12-byte file header (magic, version and declared length) and the
 * header of the first chunk, which must be JSON. It does not parse the JSON and does not check any
 * later chunk. Only the first 20 bytes of a file are read.
 */
public final class GlbHeaderValidator {
  /** Default size limit: 64 MiB. */
  public static final long DEFAULT_MAX_SIZE_BYTES = 64L * 1024L * 1024L;

  private static final int GLB_MAGIC = 0x46546C67; // "glTF"
  private static final int GLB_VERSION = 2;
  private static final int CHUNK_JSON = 0x4E4F534A; // "JSON"
  private static final int FILE_HEADER_BYTES = 12;
  private static final int CHUNK_HEADER_BYTES = 8;
  private static final int PREFIX_BYTES = FILE_HEADER_BYTES + CHUNK_HEADER_BYTES;
  private static final int CHUNK_ALIGNMENT_BYTES = 4;

  private final long maxSizeBytes;

  /**
   * Sizes read from a valid GLB header.
   *
   * @param totalLengthBytes Length of the whole asset.
   * @param jsonChunkLengthBytes Length of the JSON chunk data, including its padding.
   */
  public record GlbHeader(long totalLengthBytes, long jsonChunkLengthBytes) {}

  /** Creates a validator with {@link #DEFAULT_MAX_SIZE_BYTES}. */
  public GlbHeaderValidator() {
    this(DEFAULT_MAX_SIZE_BYTES);
  }

  /**
   * Creates a validator with its own size limit.
   *
   * @param maxSizeBytes Largest accepted asset in bytes. An asset of exactly this size is accepted.
   * @throws IllegalArgumentException If {@code maxSizeBytes} is not positive.
   */
  public GlbHeaderValidator(long maxSizeBytes) {
    if (maxSizeBytes <= 0) {
      throw new IllegalArgumentException("maxSizeBytes must be positive: " + maxSizeBytes);
    }
    this.maxSizeBytes = maxSizeBytes;
  }

  /**
   * Validates a GLB asset held in memory.
   *
   * @param glb The complete asset.
   * @return The sizes read from the header.
   * @throws CadMeshValidationException If the asset is too large or its header is invalid.
   */
  public GlbHeader validate(byte[] glb) {
    Objects.requireNonNull(glb, "glb");
    checkSize(glb.length, "byte array");
    return checkHeader(glb, glb.length, "byte array");
  }

  /**
   * Validates a GLB file. The size limit is checked before the file is opened.
   *
   * @param path The {@code .glb} file.
   * @return The sizes read from the header.
   * @throws IOException If reading the file fails.
   * @throws CadMeshValidationException If the file is missing, too large or its header is invalid.
   */
  public GlbHeader validate(Path path) throws IOException {
    Objects.requireNonNull(path, "path");
    if (!Files.isRegularFile(path)) {
      throw new CadMeshValidationException("GLB file not found: " + path);
    }
    long fileSize = Files.size(path);
    String source = path.toString();
    checkSize(fileSize, source);
    try (InputStream in = Files.newInputStream(path)) {
      return checkHeader(in.readNBytes(PREFIX_BYTES), fileSize, source);
    }
  }

  private void checkSize(long length, String source) {
    if (length > maxSizeBytes) {
      throw invalid(source, length + " bytes exceeds the limit of " + maxSizeBytes + " bytes");
    }
  }

  /** Checks the leading bytes of an asset whose complete length is {@code length}. */
  private static GlbHeader checkHeader(byte[] prefix, long length, String source) {
    if (prefix.length < FILE_HEADER_BYTES) {
      throw invalid(source, "shorter than the 12-byte GLB header");
    }
    ByteBuffer buffer = ByteBuffer.wrap(prefix).order(ByteOrder.LITTLE_ENDIAN);
    if (buffer.getInt() != GLB_MAGIC) {
      throw invalid(source, "bad magic bytes, expected ASCII 'glTF'");
    }
    long version = Integer.toUnsignedLong(buffer.getInt());
    if (version != GLB_VERSION) {
      throw invalid(source, "unsupported GLB version " + version + ", expected 2");
    }
    long declared = Integer.toUnsignedLong(buffer.getInt());
    if (declared != length) {
      throw invalid(source, "declared length " + declared + " but actual length is " + length);
    }
    if (prefix.length < PREFIX_BYTES) {
      throw invalid(source, "missing JSON chunk header");
    }
    long chunkLength = Integer.toUnsignedLong(buffer.getInt());
    if (buffer.getInt() != CHUNK_JSON) {
      throw invalid(source, "first chunk is not JSON");
    }
    if (chunkLength == 0 || chunkLength > length - PREFIX_BYTES) {
      throw invalid(source, "JSON chunk length " + chunkLength + " is empty or out of bounds");
    }
    if (chunkLength % CHUNK_ALIGNMENT_BYTES != 0) {
      throw invalid(source, "JSON chunk length " + chunkLength + " is not a multiple of 4");
    }
    return new GlbHeader(length, chunkLength);
  }

  private static CadMeshValidationException invalid(String source, String reason) {
    return new CadMeshValidationException("Invalid GLB (" + source + "): " + reason);
  }
}
