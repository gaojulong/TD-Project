#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
=============================================================================
 统一日志配置模块 (Logger Config)
 提供分级、多输出目标的日志记录功能
=============================================================================
"""

import logging
import os
from logging.handlers import RotatingFileHandler, TimedRotatingFileHandler


def setup_logger(
    name: str = "ROV_System",
    log_level: int = logging.INFO,
    log_dir: str = None,
    console_output: bool = True,
    file_output: bool = True,
    max_bytes: int = 5 * 1024 * 1024,  # 5MB
    backup_count: int = 3
) -> logging.Logger:
    """
    配置并返回一个 Logger 实例
    
    Args:
        name: Logger 名称
        log_level: 日志级别 (DEBUG, INFO, WARNING, ERROR, CRITICAL)
        log_dir: 日志文件目录，默认为当前工作目录下的 logs 文件夹
        console_output: 是否输出到控制台
        file_output: 是否输出到文件
        max_bytes: 单个日志文件最大字节数
        backup_count: 保留的备份文件数量
    
    Returns:
        配置好的 Logger 实例
    """
    logger = logging.getLogger(name)
    
    # 避免重复添加 handler
    if logger.handlers:
        return logger
    
    logger.setLevel(log_level)
    
    # 创建日志格式
    formatter = logging.Formatter(
        fmt='%(asctime)s [%(levelname)-8s] %(name)s:%(lineno)d - %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S'
    )
    
    # 详细格式（用于 DEBUG 级别）
    detailed_formatter = logging.Formatter(
        fmt='%(asctime)s [%(levelname)-8s] %(name)s:%(funcName)s:%(lineno)d - %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S.%f'
    )
    
    # 控制台 Handler
    if console_output:
        console_handler = logging.StreamHandler()
        console_handler.setLevel(log_level)
        console_handler.setFormatter(formatter)
        logger.addHandler(console_handler)
    
    # 文件 Handler
    if file_output:
        if log_dir is None:
            log_dir = os.path.join(os.getcwd(), 'logs')
        
        # 创建日志目录
        os.makedirs(log_dir, exist_ok=True)
        
        # 主日志文件（按大小轮转）
        log_file = os.path.join(log_dir, f'{name}.log')
        file_handler = RotatingFileHandler(
            log_file,
            maxBytes=max_bytes,
            backupCount=backup_count,
            encoding='utf-8'
        )
        file_handler.setLevel(log_level)
        file_handler.setFormatter(formatter)
        logger.addHandler(file_handler)
        
        # 错误日志文件（单独记录 ERROR 及以上）
        error_log_file = os.path.join(log_dir, f'{name}_error.log')
        error_handler = RotatingFileHandler(
            error_log_file,
            maxBytes=max_bytes,
            backupCount=backup_count,
            encoding='utf-8'
        )
        error_handler.setLevel(logging.ERROR)
        error_handler.setFormatter(detailed_formatter)
        logger.addHandler(error_handler)
        
        # 警告日志文件（单独记录 WARNING 及以上）
        warning_log_file = os.path.join(log_dir, f'{name}_warning.log')
        warning_handler = TimedRotatingFileHandler(
            warning_log_file,
            when='midnight',
            interval=1,
            backupCount=7,
            encoding='utf-8'
        )
        warning_handler.setLevel(logging.WARNING)
        warning_handler.setFormatter(formatter)
        logger.addHandler(warning_handler)
    
    return logger


def get_logger(name: str = None) -> logging.Logger:
    """
    获取已配置的 Logger 实例
    
    Args:
        name: Logger 名称，如果为 None 则使用调用者的模块名
    
    Returns:
        Logger 实例
    """
    if name is None:
        import inspect
        frame = inspect.currentframe().f_back
        module = inspect.getmodule(frame)
        name = module.__name__ if module else 'unknown'
    
    return logging.getLogger(name)


# 预定义的日志级别快捷方式
LOG_LEVELS = {
    'DEBUG': logging.DEBUG,
    'INFO': logging.INFO,
    'WARNING': logging.WARNING,
    'ERROR': logging.ERROR,
    'CRITICAL': logging.CRITICAL
}
